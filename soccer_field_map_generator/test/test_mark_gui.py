# Copyright (c) 2023 Hamburg Bit-Bots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


from io import StringIO
from pathlib import Path
import tkinter as tk
from unittest.mock import patch

import pytest
from soccer_field_map_generator.gui import MapGeneratorGUI
import yaml


@pytest.fixture
def gui():
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('GUI tests require a display or Xvfb')
    try:
        yield MapGeneratorGUI(root)
    finally:
        root.destroy()


def test_shape_controls_and_serialization(gui):
    inputs = gui.parameter_input
    assert inputs.parameter_values['mark_type'].get() == 'Disc'
    assert inputs.get_parameters()['mark_type'] == 'point'
    assert inputs.get_parameters()['disc_diameter'] == 10
    cross = inputs.parameter_ui_elements['cross_length']['ui_element']
    disc = inputs.parameter_ui_elements['disc_diameter']['ui_element']
    assert str(cross['state']) == 'disabled'
    assert str(disc['state']) == 'normal'
    inputs.parameter_values['mark_type'].set('Cross')
    gui.update_map()
    assert inputs.get_parameters()['mark_type'] == 'cross'
    assert str(cross['state']) == 'normal'
    assert str(disc['state']) == 'disabled'


def test_loading_legacy_config_resets_dimensions(gui):
    path = Path(__file__).parents[2] / 'examples' / 'disc_marks.yaml'
    config = yaml.safe_load(path.read_text())
    parameters = config['parameters']
    parameters.pop('cross_length')
    parameters.pop('disc_diameter')
    parameters.update(mark_type='cross', stroke_width=7)
    inputs = gui.parameter_input
    inputs.parameter_values['cross_length'].set(99)
    inputs.parameter_values['disc_diameter'].set(99)
    with patch(
        'soccer_field_map_generator.gui.filedialog.askopenfile',
        return_value=StringIO(yaml.safe_dump(config)),
    ):
        gui.load_config()
    loaded = inputs.get_parameters()
    assert loaded['cross_length'] == 30
    assert loaded['disc_diameter'] == 28
    assert loaded['mark_type'] == 'cross'
    assert inputs.parameter_values['mark_type'].get() == 'Cross'
