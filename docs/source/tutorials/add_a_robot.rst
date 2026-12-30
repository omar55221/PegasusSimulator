Add your own robot
==================

This page adds a robot that drives, with a TurtleBot3 Burger as the example. The last section says what is different for an arm. You need
the `installation <https://github.com/omar55221/PegasusSimulator/blob/warehouse-team-6.3/docs/source/tutorials/warehouse_team.rst#install>`__
for the warehouse team.

1. Get the description of the robot
-----------------------------------

ROS 2 describes robots in URDF files. Many robots have a package with such a file. If it contains ``xacro`` commands, ``xacro`` turns it
into a normal URDF file:

.. code:: bash

    sudo apt install -y ros-jazzy-turtlebot3-description
    source /opt/ros/jazzy/setup.bash
    xacro /opt/ros/jazzy/share/turtlebot3_description/urdf/turtlebot3_burger.urdf > ~/turtlebot3_burger.urdf

2. Import it
------------

.. code:: bash

    isaac_run ~/PegasusSimulator/tools/import_robot.py ~/turtlebot3_burger.urdf --name TurtleBot3_Burger

This writes the robot to ``extensions/pegasus.simulator/pegasus/simulator/assets/Robots/TurtleBot3_Burger``, and prints what the next step
needs:

.. code:: text

    Body:   /Geometry/base_footprint
    Joints: wheel_left_joint, wheel_right_joint
    Frames: base_footprint, wheel_left_link, wheel_right_link, base_link, caster_back_link, imu_link, base_scan

If it can't find a mesh, tell it where the package is, for example with ``--package turtlebot3_description=FOLDER``.

3. Describe it
--------------

Create ``extensions/pegasus.simulator/pegasus/simulator/logic/vehicles/ground_robots/turtlebot3_burger.py``:

.. code:: python

    from pegasus.simulator.logic.backends import ROS2GroundRobotBackend
    from pegasus.simulator.logic.sensors import IMU, Lidar2D
    from pegasus.simulator.logic.vehicles.ground_robot import GroundRobotConfig
    from pegasus.simulator.params import ROBOTS_ASSETS


    class TurtleBot3BurgerConfig(GroundRobotConfig):

        def __init__(self):
            super().__init__()
            self.stage_prefix = "turtlebot3"
            self.usd_file = ROBOTS_ASSETS + "/TurtleBot3_Burger/turtlebot3_burger.usda"
            self.body = "/Geometry/base_footprint"

            # The size of the wheels [m] and their joints. 0 means that they are normal wheels
            self.wheel_radius = 0.033
            self.wheel_width = 0.018
            self.wheels = {"wheel_left_joint": 0, "wheel_right_joint": 0}

            # Fastest speed forwards, sideways [m/s] and turning [rad/s]
            self.max_velocity = [0.22, 0.0, 2.84]

            self.sensors = [
                Lidar2D({"frame": "base_scan", "num_rays": 360, "min_range": 0.12, "max_range": 3.5, "update_rate": 5.0}),
                IMU()
            ]
            self.backends = [ROS2GroundRobotBackend({"pub_odom_tf": True})]

Where the numbers come from:

.. list-table::
    :header-rows: 1

    * - Setting
      - Where to find it
    * - ``wheel_radius``, ``wheel_width``
      - The cylinders in the ``collision`` part of the wheels in the URDF file: ``radius`` and ``length``
    * - ``wheels``
      - The driven wheels among the joints that the import printed. For mecanum wheels, use -1 for the front left and back right one, and 1
        for the other two
    * - ``max_velocity``
      - The data sheet of the robot. The middle number is 0 unless it can drive sideways
    * - ``frame`` of the lidar
      - The frames that the import printed
    * - The other settings of the lidar
      - Its data sheet, or the ``gazebo`` part of the URDF file

``GroundRobotConfig`` and ``ROS2GroundRobotBackend`` explain all the other settings, such as the names of the topics.

4. Drive it
-----------

Copy example 12, and replace the ROSMASTER X3:

.. code:: python

    from pegasus.simulator.logic.vehicles.ground_robot import GroundRobot
    from pegasus.simulator.logic.vehicles.ground_robots.turtlebot3_burger import TurtleBot3BurgerConfig

    GroundRobot("/World/turtlebot3", TurtleBot3BurgerConfig(), [0.0, 0.0, 0.0])

The position is the one of the body. A ``base_footprint`` is usually on the ground, so its height is 0. The one of the ROSMASTER X3 is at
the height of its axles, so that robot starts at a height of 0.0325 m.

Then drive it with ``ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true``, and check that:

- it stands still when you don't press anything, and doesn't fall over,
- it drives as fast as ``ros2 topic echo /odom --field twist.twist`` says,
- the lidar in RViz shows the boxes where they are. Set *Fixed Frame* to ``odom`` and add ``/scan``.

Several robots need different names for their topics. Give each backend its own ``namespace``.

An arm
------

An arm is bolted down, so import it with ``--fixed-base``. Its configuration inherits ``RoboticArmConfig``:

.. list-table::
    :header-rows: 1

    * - Setting
      - What it is
    * - ``joints``
      - The names of the joints, from the base to the hand
    * - ``gripper_joint``, ``gripper_followers``
      - The joint that opens and closes the gripper, and the ones that move with it. The URDF file has them as ``mimic`` joints with a
        ``multiplier``
    * - ``arm_motor``, ``gripper_motor``
      - How strong and stiff the motors are. Start with the default ones. If the arm shakes or sinks, change the stiffness and damping

``mycobot_280.py`` in the folder ``robotic_arms`` is a complete example.

Before you publish it
---------------------

- Copy the license of the robot's package into its folder in ``assets/Robots``, and say where the model comes from.
- Add a test to ``tests/test_robots.py``, for example that the robot drives as commanded.
