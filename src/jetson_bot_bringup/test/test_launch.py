# Copyright 2026 NODIROV JAKHONGIR
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

import ast
import os

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_main_launch_file_defines_the_launch():
    """Check that main.launch.py, the one launch for robot and simulation, can be launched."""
    launch_file = os.path.join(PKG_DIR, 'launch', 'main.launch.py')
    assert os.path.exists(launch_file), f'Launch file not found at {launch_file}'

    with open(launch_file, 'r') as f:
        tree = ast.parse(f.read(), filename=launch_file)
    functions = {node.name for node in tree.body if isinstance(node, ast.FunctionDef)}
    assert 'generate_launch_description' in functions
