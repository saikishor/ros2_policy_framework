"""Sphinx directives rendering a generate_parameter_library YAML file as parameter docs.

Adapted from the ``_ext/generate_parameter_library.py`` extension of control.ros.org (the
ros2_control documentation). The details use the same RST templates of
``generate_parameter_library_py``, so each parameter reads the same here as on control.ros.org.
The default config is built from the YAML here instead of with ``DefaultConfigMarkdown``, which
writes C++ values (``{}`` for an empty array, ``0.0`` for an integer) and sorts the names.

Usage, with paths relative to the ``.rst`` file (or to ``docs/`` with a leading ``/``)::

   .. generate_parameter_library_default:: ../policy_framework/params/plugins/sources/imu_source_parameters.yaml
      :node: policy_node
      :prefix: <source>

   .. generate_parameter_library_details:: ../policy_framework/params/plugins/sources/imu_source_parameters.yaml
      optional/context.yaml

Requires ``generate_parameter_library_py`` (ROS 2 package, or pip-installed from its git
repository, see ``.github/workflows/docs.yml``). A YAML file the library rejects fails the build.
"""

import yaml
from docutils import nodes
from docutils.parsers.rst import directives
from docutils.statemachine import ViewList
from sphinx.util.docutils import SphinxDirective
from sphinx.util.nodes import nested_parse_with_titles

from generate_parameter_library_py.generate_markdown import (
    ParameterDetailMarkdown,
    RuntimeParameterDetailMarkdown,
)
from generate_parameter_library_py.parse_yaml import GenerateCode


class _YamlDirective(SphinxDirective):
    """Base: parse the YAML file of the first argument and render generated RST."""

    def _path(self, index):
        path = self.env.relfn2path(self.arguments[index], self.env.docname)[1]
        # Rebuild the page when the file changes, not only when the .rst does.
        self.env.note_dependency(path)
        return path

    def _parse(self):
        gen = GenerateCode("rst")
        gen.parse(self._path(0), "")
        return gen

    def _render(self, text):
        rst = ViewList()
        for line in text.splitlines():
            rst.append(line, self.arguments[0])
        section = nodes.section()
        section.document = self.state.document
        nested_parse_with_titles(self.state, rst, section)
        return section.children


class GenerateParameterLibraryDetails(_YamlDirective):
    """Render each parameter of a YAML file: name, type, description, default, constraints.

    The first argument is the YAML file. Runtime parameters (``__map_<key>`` names) follow
    the static ones, written with ``<key>`` in the name.

    The optional second argument is a context YAML file mapping an entry title to RST text, for
    parameters the YAML cannot hold (declared in code, e.g. names that come from the model) or
    notes on a group. An entry whose title's first word starts a parameter name is placed
    before that parameter; the others are appended at the end, in file order.
    """

    required_arguments = 1
    optional_arguments = 1

    def run(self):
        gen = self._parse()
        names = [p.parameter_name for p in gen.declare_parameters]
        items = [str(ParameterDetailMarkdown(p)) for p in gen.declare_parameters]
        items += [str(RuntimeParameterDetailMarkdown(p)) for p in gen.declare_dynamic_parameters]
        names += [p.parameter_name for p in gen.declare_dynamic_parameters]

        context = {}
        if len(self.arguments) > 1:
            with open(self._path(1)) as f:
                context = yaml.safe_load(f) or {}
        for title, text in context.items():
            # Same layout as a generated entry: the title, then its text indented.
            entry = title + "\n" + "\n".join("  " + line for line in str(text).splitlines())
            key = title.split()[0]
            at = next((i for i, n in enumerate(names) if n.startswith(key)), len(items))
            items.insert(at, entry + "\n")
            names.insert(at, title)

        return self._render("\n".join(items))


def _defaults(group):
    """Map each parameter of a YAML group to its default_value (None when it has none).

    A parameter is a mapping with a string ``type``; any other mapping is a group, and a
    ``__map_<key>`` group (one entry per name listed in ``<key>``) is written ``<key>``.
    """
    out = {}
    for name, value in group.items():
        if not isinstance(value, dict):
            continue
        name = "<" + name[len("__map_") :] + ">" if name.startswith("__map_") else name
        if isinstance(value.get("type"), str):
            out[name] = value.get("default_value")
        else:
            out[name] = _defaults(value)
    return out


class GenerateParameterLibraryDefault(_YamlDirective):
    """Render the defaults of a YAML file as a parameter file (a YAML code block).

    A parameter without a default (required) is written ``null``. Options: ``:node:`` the
    node name at the top (default: the YAML file's namespace), and ``:prefix:`` a dotted prefix
    the parameters are nested under (e.g. ``<policy>`` for a plugin that reads its parameters
    under the policy name).
    """

    required_arguments = 1
    option_spec = {"node": directives.unchanged, "prefix": directives.unchanged}

    def run(self):
        # Parsing with the library first fails the build on a definition it would reject.
        self._parse()
        with open(self._path(0)) as f:
            ((namespace, group),) = yaml.safe_load(f).items()
        params = _defaults(group)
        for key in reversed(self.options.get("prefix", "").split(".")):
            if key:
                params = {key: params}
        doc = {self.options.get("node", namespace): {"ros__parameters": params}}
        text = yaml.safe_dump(doc, sort_keys=False, default_flow_style=False)
        return self._render(
            ".. code-block:: yaml\n\n" + "\n".join("   " + line for line in text.splitlines())
        )


def setup(app):
    app.add_directive("generate_parameter_library_details", GenerateParameterLibraryDetails)
    app.add_directive("generate_parameter_library_default", GenerateParameterLibraryDefault)
    return {"parallel_read_safe": True, "parallel_write_safe": True}
