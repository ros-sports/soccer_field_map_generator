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

import cv2
import numpy as np
import pytest
from soccer_field_map_generator.generator import generate_map_image, load_config_file
import yaml


@pytest.fixture
def parameters():
    config = Path(__file__).parents[2] / 'examples' / 'disc_marks.yaml'
    with config.open() as stream:
        return load_config_file(stream)


def penalty_crop(parameters):
    image = generate_map_image(parameters)
    x = parameters['border_strip_width'] + parameters['penalty_mark_distance']
    y = parameters['border_strip_width'] + parameters['field_width'] // 2
    rows = slice(y - 40, y + 41)
    columns = slice(x - 40, x + 41)
    return image[rows, columns]


@pytest.mark.parametrize('mark_type', ['point', 'cross'])
def test_legacy_rendering(parameters, mark_type):
    parameters.pop('disc_diameter')
    parameters.pop('cross_length')
    parameters.update(mark_type=mark_type, invert=False)
    expected = np.zeros((81, 81, 3), dtype=np.uint8)
    width = parameters['stroke_width']
    if mark_type == 'point':
        cv2.circle(expected, (40, 40), width * 2, (255, 255, 255), -1)
    else:
        cv2.line(expected, (40, 25), (40, 55), (255, 255, 255), width)
        cv2.line(expected, (25, 40), (55, 40), (255, 255, 255), width)
    np.testing.assert_array_equal(penalty_crop(parameters), expected)


@pytest.mark.parametrize(
    'mark_type, dimension',
    [
        ('point', 'disc_diameter'),
        ('cross', 'cross_length'),
    ],
)
def test_mark_dimensions_are_independent(parameters, mark_type, dimension):
    parameters['mark_type'] = mark_type
    before = penalty_crop(parameters)
    parameters['field_feature_size'] *= 2
    np.testing.assert_array_equal(penalty_crop(parameters), before)
    parameters[dimension] *= 2
    assert not np.array_equal(penalty_crop(parameters), before)


def test_disc_is_independent_of_line_width(parameters):
    before = penalty_crop(parameters)
    parameters['stroke_width'] *= 2
    np.testing.assert_array_equal(penalty_crop(parameters), before)


def test_odd_disc_diameter_preserves_half_pixel_radius(parameters):
    parameters.update(disc_diameter=15, invert=False)
    expected = np.zeros((81, 81, 3), dtype=np.uint8)
    cv2.circle(expected, (80, 80), 15, (255, 255, 255), -1, shift=1)
    np.testing.assert_array_equal(penalty_crop(parameters), expected)
    parameters['disc_diameter'] = 14
    assert not np.array_equal(penalty_crop(parameters), expected)


@pytest.mark.parametrize(
    'map_type', ['corners', 'tcrossings', 'crosses', 'field_features']
)
@pytest.mark.parametrize('style', ['exact', 'blob'])
def test_feature_maps_are_unchanged(parameters, map_type, style):
    parameters.update(map_type=map_type, field_feature_style=style)
    before = generate_map_image(parameters)
    parameters.update(cross_length=60, disc_diameter=20)
    np.testing.assert_array_equal(generate_map_image(parameters), before)


def test_load_legacy_config_resolves_dimensions(parameters):
    parameters.pop('disc_diameter')
    parameters.pop('cross_length')
    parameters.update(mark_type='cross', stroke_width=7)
    stream = StringIO(
        yaml.safe_dump(
            {
                'header': {'version': '1.0', 'type': 'map_generator_config'},
                'parameters': parameters,
            }
        )
    )
    loaded = load_config_file(stream)
    assert loaded['mark_type'] == 'cross'
    assert loaded['cross_length'] == 30
    assert loaded['disc_diameter'] == 28
    np.testing.assert_array_equal(
        generate_map_image(loaded), generate_map_image(parameters)
    )


@pytest.mark.parametrize('dimension', ['cross_length', 'disc_diameter'])
@pytest.mark.parametrize('value', [0, -1, 1.5, True])
def test_invalid_dimensions(parameters, dimension, value):
    parameters[dimension] = value
    with pytest.raises(ValueError, match=dimension):
        generate_map_image(parameters)


@pytest.mark.parametrize(
    'mark_type, dimension',
    [
        ('point', 'disc_diameter'),
        ('cross', 'cross_length'),
    ],
)
def test_all_marks_change(parameters, mark_type, dimension):
    parameters.update(mark_type=mark_type, invert=False)
    before = generate_map_image(parameters)
    parameters[dimension] *= 2
    after = generate_map_image(parameters)
    center_x = parameters['border_strip_width'] + parameters['field_length'] // 2
    left_x = parameters['border_strip_width'] + parameters['penalty_mark_distance']
    right_x = center_x * 2 - left_x
    for x in (left_x, center_x, right_x):
        columns = slice(x - 40, x + 41)
        assert not np.array_equal(before[:, columns], after[:, columns])


def test_odd_cross_length_is_not_rounded_down(parameters):
    parameters.update(mark_type='cross', cross_length=15)
    before = penalty_crop(parameters)
    parameters['cross_length'] = 14
    assert not np.array_equal(penalty_crop(parameters), before)
