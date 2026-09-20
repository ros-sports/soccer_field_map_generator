# Soccer Field Map Generator

[![Build and Test (humble)](../../actions/workflows/build_and_test_humble.yaml/badge.svg?branch=rolling)](../../actions/workflows/build_and_test_humble.yaml?query=branch:rolling)
[![Build and Test (jazzy)](../../actions/workflows/build_and_test_jazzy.yaml/badge.svg?branch=rolling)](../../actions/workflows/build_and_test_jazzy.yaml?query=branch:rolling)
[![Build and Test (rolling)](../../actions/workflows/build_and_test_rolling.yaml/badge.svg?branch=rolling)](../../actions/workflows/build_and_test_rolling.yaml?query=branch:rolling)

This repository contains a tool for generating soccer field maps. It includes a GUI for interactively creating and editing maps, as well as a command-line interface for scripted map generation.

## Installation

### Installation using ROS 2

To install the tool, run the following commands in your colcon workspace:

```shell
git clone git@github.com:ros-sports/soccer_field_map_generator.git src/soccer_field_map_generator
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

Don't forget to source your workspace after building:

```shell
source install/setup.bash
```

### Installation using only Python

First I would recommend creating a virtual environment:

```shell
python3 -m venv venv
source venv/bin/activate
```

Then install the tool using pip:

```shell
pip install "git+https://github.com/ros-sports/soccer_field_map_generator.git#subdirectory=soccer_field_map_generator"
```


## Usage

### GUI

To launch the GUI, run the following command:

```shell
ros2 run soccer_field_map_generator gui
```

or this command if you installed the tool using pip:

```shell
python -m soccer_field_map_generator.gui
```

You should see a window like this:

![GUI](gui.png)

### CLI

To generate a map using the command-line interface, run the following command:

```shell
ros2 run soccer_field_map_generator cli [output_file] [config_file] [options]
```

or this command if you installed the tool using pip:

```shell
python -m soccer_field_map_generator.cli [output_file] [config_file] [options]
```


### Center and penalty marks

The GUI's **Mark Shape** selector switches between **Disc** (`mark_type: point`
in YAML) and **Cross** (`mark_type: cross`). The selection applies to the center
mark and both penalty marks in line maps. New GUI configurations use discs.

- **Cross Length** (`cross_length`) is the full endpoint-to-endpoint span of each
  cross bar in centimeters. Stroke caps extend beyond the endpoints, and
  `stroke_width` controls the bar thickness.
- **Disc Diameter** (`disc_diameter`) is the diameter of the filled circle in
  centimeters, independent of `stroke_width`.

Both dimensions must be positive integers. The GUI enables the dimension control
for the selected shape and saves both dimensions. Odd dimensions retain their
half-pixel endpoints or radius during rasterization.

See [the disc-mark configuration](examples/disc_marks.yaml) for a complete CLI input.
Choose the disc diameter for the field type from the HSL rules'
[field dimensions](https://github.com/RoboCup-HumanoidSoccerLeague/HSL-Rules/blob/06c44d4b0ea2fd3cd4fdcc2a7cb907f6ace400dc/rules/environment.tex#L102-L119).
The GUI default corresponds to the small and middle fields; large fields require
the corresponding diameter from the table.

Older configurations without these dimensions retain the previous fixed cross
length and the disc diameter derived from their stroke width. Loading and saving
an older configuration makes those dimensions explicit.

`field_feature_size` continues to control feature-map representations, including
exact crosses and blobs. It does not set physical mark dimensions in line maps.
Distance maps generated from line maps use the configured physical marks.
