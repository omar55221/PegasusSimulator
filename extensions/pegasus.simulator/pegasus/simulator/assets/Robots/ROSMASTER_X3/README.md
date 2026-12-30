# ROSMASTER X3

The Yahboom ROSMASTER X3, a small robot with mecanum wheels, a lidar and a depth camera.

The model comes from the package `yahboom_rosmaster_description` of [Automatic Addison](https://github.com/automaticaddison/yahboom_rosmaster) (branch `lyrical`, commit `6f99244`). It has a BSD-3-Clause license, see `LICENSE`.

`tools/import_robot.py` converted it for Isaac Sim. It joined the parts that can't move, and simplified the meshes (mean error at most 0.1 mm).
