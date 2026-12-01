"""Sphinx directive rendering a generate_parameter_library YAML file as parameter docs.

Adapted from the ``_ext/generate_parameter_library.py`` extension of control.ros.org (the
ros2_control documentation), which uses the same RST templates of
``generate_parameter_library_py``. Only the details directive is kept, so each parameter
reads the same here as on control.ros.org.

Usage, with the path relative to the ``.rst`` file (or to ``docs/`` with a leading ``/``)::

   .. generate_parameter_library_details:: ../policy_framework/params/hosts/policy_node_parameters.yaml

Requires ``generate_parameter_library_py`` (ROS 2 package, or pip-installed from its git
repository, see ``.github/workflows/docs.yml``). A YAML file the library rejects fails the build.
"""

from docutils import nodes
from docutils.statemachine import ViewList
from sphinx.util.docutils import SphinxDirective
from sphinx.util.nodes import nested_parse_with_titles

from generate_parameter_library_py.generate_markdown import (
    ParameterDetailMarkdown,
    RuntimeParameterDetailMarkdown,
)
from generate_parameter_library_py.parse_yaml import GenerateCode


class GenerateParameterLibraryDetails(SphinxDirective):
    """Render each parameter of a YAML file: name, type, description, default, constraints.

    The single argument is the YAML file. Runtime parameters (``__map_<key>`` names) follow
    the static ones, written with ``<key>`` in the name.
    """

    required_arguments = 1

    def run(self):
        yaml_file = self.env.relfn2path(self.arguments[0], self.env.docname)[1]
        # Rebuild the page when the YAML changes, not only when the .rst does.
        self.env.note_dependency(yaml_file)

        gen = GenerateCode("rst")
        gen.parse(yaml_file, "")
        details = [str(ParameterDetailMarkdown(p)) for p in gen.declare_parameters]
        details += [
            str(RuntimeParameterDetailMarkdown(p)) for p in gen.declare_dynamic_parameters
        ]

        rst = ViewList()
        for line in "\n".join(details).splitlines():
            rst.append(line, yaml_file)
        section = nodes.section()
        section.document = self.state.document
        nested_parse_with_titles(self.state, rst, section)
        return section.children


def setup(app):
    app.add_directive("generate_parameter_library_details", GenerateParameterLibraryDetails)
    return {"parallel_read_safe": True, "parallel_write_safe": True}
