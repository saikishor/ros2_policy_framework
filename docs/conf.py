# Sphinx configuration: `sphinx-build -b html docs docs/_build/html` (needs Graphviz's `dot`
# and generate_parameter_library_py, see .github/workflows/docs.yml).
project = "ros2_policy_framework"
copyright = "2026, PAL Robotics S.L."
import os
import sys

# Local extensions: generate_parameter_library renders the params/ YAML files (parameters.rst).
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "_ext"))

extensions = ["sphinx.ext.graphviz", "sphinx.ext.extlinks", "generate_parameter_library"]
# :pr:`42` links to a pull request of the repository (release_notes.rst).
extlinks = {"pr": ("https://github.com/saikishor/ros2_policy_framework/pull/%s", "#%s")}
graphviz_output_format = "svg"
exclude_patterns = ["_build"]
html_theme = "sphinx_rtd_theme"  # pip install sphinx-rtd-theme
html_theme_options = {"navigation_depth": 3}
html_static_path = ["_static"]
html_css_files = ["custom.css"]
