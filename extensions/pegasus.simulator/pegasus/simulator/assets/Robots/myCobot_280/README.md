# myCobot 280

The Elephant Robotics myCobot 280, a small arm with six joints and a gripper.

The model comes from the package `mycobot_description` of [Automatic Addison](https://github.com/automaticaddison/mycobot_ros2) (branch `lyrical`, commit `e5e573d`). It has a BSD-3-Clause license, see `LICENSE`.

`tools/import_robot.py --fixed-base` converted it for Isaac Sim. It joined the parts that can't move, and simplified the meshes (mean error at most 0.1 mm).
