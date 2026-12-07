
# K9 State Lattice Motion Primitives

Differential-drive motion primitives for the K9 robot.

## Configuration

- Motion model: diff
- Grid resolution: 0.05 m
- Turning radius for curved primitives: 0.20 m
- Headings: 16
- Motion primitives: 96
- Supports rotation in place

## Files

- k9_diff_config.json — Generator configuration
- k9_diff_005.json — Generated motion primitives

## Regeneration

Generated using the ROS 2 Jazzy Nav2
generate_motion_primitives.py utility.

Install the generator dependencies in an isolated
Python environment:

    pip install numpy matplotlib rtree

Then, from the Nav2 lattice_primitives directory:

    PYTHONPATH="" /path/to/venv/bin/python3 \
      generate_motion_primitives.py \
      --config /path/to/k9_diff_config.json \
      --output /path/to/k9_diff_005.json

The generated JSON must be installed with k9_ros2_nav.

Do not regenerate the lattice with different parameters
without repeating the navigation commissioning tests.
