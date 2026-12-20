
# K9 State Lattice Motion Primitives

Differential-drive motion primitives for the K9 robot.

## Configuration

- Motion model: diff
- Grid resolution: 0.025 m (validated navigation default) and legacy 0.05 m
- Turning radius for curved primitives: 0.20 m
- Headings: 32 validated (legacy 16)
- Motion primitives: 296 (validated 32-heading set, longest ~0.447 m)
- Supports rotation in place

## Files

- k9_diff_config.json — Legacy generator configuration
- k9_diff_005.json — Legacy 5 cm / 16-heading primitives
- k9_diff_0025_h32_config.json — Validated 2.5 cm / 32-heading configuration
- k9_diff_0025_h32.json — Validated 2.5 cm / 32-heading primitives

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
