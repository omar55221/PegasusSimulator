A drone, a ground robot and two arms in a warehouse
===================================================

In this example, a robotic arm puts three parcels on a ground robot. The robot finds its way through a warehouse with its lidar, and a
second arm unloads it. A drone follows the robot from above. All of them are controlled with ROS 2:

.. list-table::
    :header-rows: 1

    * - Robot
      - Model
      - Controlled by
    * - Ground robot
      - Yahboom ROSMASTER X3 with mecanum wheels, lidar, motion sensor and depth camera
      - Nav2, the navigation of ROS 2
    * - Two arms
      - Elephant Robotics myCobot 280 with a gripper
      - Joint trajectories. MoveIt works as well
    * - Drone
      - 3DR Iris
      - PX4

The ground robot and the arms come from the ROS 2 packages of `Automatic Addison <https://automaticaddison.com>`__, and so do the
settings of Nav2. Their topics and actions have the same names as in his Gazebo simulations, so software for those works here too.

.. figure:: ../../_static/tutorials/warehouse_team_rviz.png
    :width: 700px
    :align: center

    The team in RViz: the robot with its planned path (blue) and what its lidar sees (red). The drone is above it, on the left.

Install
-------

First install `Isaac Sim, PX4 and ROS 2 <https://github.com/omar55221/PegasusSimulator/blob/warehouse-team-6.3/docs/source/setup/isaac_sim_6_3.rst>`__.
The autopilot on that page isn't needed. Then get this version of Pegasus and the navigation of ROS 2:

.. code:: bash

    cd ~/PegasusSimulator
    git fetch
    git switch warehouse-team-6.3

    sudo apt install -y ros-jazzy-control-msgs ros-jazzy-navigation2 ros-jazzy-robot-localization ros-jazzy-teleop-twist-keyboard

For ROS 2 Lyrical, replace ``jazzy`` with ``lyrical`` and start all the simulations on this page with ``isaac_run --ros lyrical``.

Run
---

Start the simulation in one terminal:

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/14_warehouse_team.py

The first start downloads the warehouse, which can take a few minutes. When the robots stand in it, start the mission in a second terminal:

.. code:: bash

    source /opt/ros/jazzy/setup.bash
    ros2 launch ~/PegasusSimulator/examples/ros2/warehouse_team.launch.py rviz:=true

This is what should happen:

#. The first arm puts the parcels on the robot, one after the other. The drone takes off before the last one.
#. The robot drives around the shelves to the second arm, and the drone follows it.
#. The robot parks next to the table, and the arm takes the parcels.
#. The robot and the drone go back to where they started.

The second terminal says what the team does. After about 190 seconds of simulated time it ends with ``Done: 3 of 3 parcels delivered``.
With ``parcels:=1`` it takes about 135 seconds.

To run the mission again, press *Stop* and *Play* in Isaac Sim, and then repeat the second command. Without a screen, stop and start
both programs.

Give your own orders
--------------------

Start the navigation without the mission:

.. code:: bash

    ros2 launch ~/PegasusSimulator/examples/ros2/navigation.launch.py rviz:=true

- **Ground robot:** click *2D Goal Pose* in RViz, then click on the map and drag in the direction in which the robot should look.
- **Drone:** wait a few seconds after the start, and then:

.. code:: bash

    ros2 service call /drone0/takeoff std_srvs/srv/Trigger
    ros2 topic pub --once /drone0/goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: -4.0, y: -5.0, z: 2.5}, orientation: {w: 1.0}}}"
    ros2 service call /drone0/land std_srvs/srv/Trigger

- **Gripper:** 0.14 is open, and -0.5 is closed.

.. code:: bash

    ros2 action send_goal /loading_arm/gripper_action_controller/gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {name: [gripper_controller], position: [-0.3]}}"

To change the mission itself, start with ``examples/ros2/warehouse_mission.py``. It is a short list of orders, such as
``loading_arm.pick_up(...)`` and ``robot.navigate(...)``. The places of everything are in ``warehouse_layout.py`` next to it.

One robot at a time
-------------------

These examples are smaller, and need less graphics memory.

**The ground robot**, driven with the keyboard. The second command also shows how to look at the camera:

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/12_ros2_ground_robot.py

    # In a second terminal. Press i to drive, k to stop, and hold Shift to go sideways
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/mecanum_drive_controller/cmd_vel

    # In a third terminal: choose /cam_1/color/image_raw
    ros2 run rqt_image_view rqt_image_view

**The arm**, which picks up a parcel and puts it down again:

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/13_ros2_robotic_arm.py

    # In a second terminal
    python3 ~/PegasusSimulator/examples/ros2/pick_and_place.py

**The arm with MoveIt**, with the configuration of Automatic Addison. His launch files expect it in ``~/ros2_ws``. Use the ``lyrical``
branch with ROS 2 Jazzy too, because the one for Jazzy uses an older action for the gripper:

.. code:: bash

    sudo apt install -y ros-jazzy-moveit ros-jazzy-moveit-planners-stomp ros-jazzy-rviz-visual-tools ros-jazzy-urdf-tutorial
    git clone -b lyrical https://github.com/automaticaddison/mycobot_ros2.git ~/ros2_ws/src/mycobot_ros2
    cd ~/ros2_ws
    colcon build --packages-select mycobot_description mycobot_moveit_config
    source install/setup.bash

    # While example 13 runs
    ros2 launch mycobot_description robot_state_publisher.launch.py use_rviz:=false jsp_gui:=false use_sim_time:=true &
    ros2 launch mycobot_moveit_config move_group.launch.py

In RViz, choose a *Goal State* such as *ready*, and click *Plan & Execute*. The error about ``ExecuteTaskSolutionCapability`` at the start
doesn't matter here.

In another world
----------------

``Warehouse`` is a warehouse with fewer shelves. The navigation needs maps of each world. The first command makes them, and quits:

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/14_warehouse_team.py --headless --world Warehouse --save-maps ~/my_warehouse
    isaac_run ~/PegasusSimulator/examples/14_warehouse_team.py --world Warehouse

    # In a second terminal
    ros2 launch ~/PegasusSimulator/examples/ros2/warehouse_team.launch.py map:=$HOME/my_warehouse

Topics and actions
------------------

.. list-table::
    :header-rows: 1

    * - Name
      - Type
      - What it does
    * - ``/mecanum_drive_controller/cmd_vel``
      - ``TwistStamped``
      - Drives the ground robot. It stops when nothing comes in for half a second
    * - ``/mecanum_drive_controller/odom``, ``/scan``, ``/imu/data``
      - ``Odometry``, ``LaserScan``, ``Imu``
      - The sensors of the ground robot
    * - ``/cam_1/color/image_raw``, ``/cam_1/color/camera_info``, ``/cam_1/depth``
      - ``Image``, ``CameraInfo``
      - Its camera, only in example 12
    * - ``/loading_arm/arm_controller/follow_joint_trajectory``
      - ``FollowJointTrajectory``
      - Moves an arm. The other one is called ``/unloading_arm``, and in example 13 the name has nothing in front
    * - ``/loading_arm/gripper_action_controller/gripper_cmd``
      - ``ParallelGripperCommand``
      - Moves its gripper. The result says ``stalled: true`` when it holds something
    * - ``/drone0/goal_pose``, ``/drone0/takeoff``, ``/drone0/land``
      - ``PoseStamped``, ``Trigger``
      - Flies the drone
    * - ``/drone0/pose``, ``/drone0/state``
      - ``PoseStamped``, ``String``
      - Where the drone is and what it does
    * - ``/parcels``
      - ``PoseArray``
      - Where the parcels are
    * - ``/clock``
      - ``Clock``
      - The time of the simulation. Start your own nodes with ``use_sim_time:=true``

What is different from reality
------------------------------

- The simulation tells the arms where the parcels are. A real arm would find them with a camera.
- The wheels don't slip. A force on the robot makes it drive as commanded, never stronger than what wheels could transfer to the ground.
- The lidar uses the physics engine and not the graphics card. It sees the shapes that things collide with, which can be simpler than what
  you see.

The grippers hold the parcels only by friction, so they can lose them. The robot doesn't know its own position either: it finds itself on the
map with the lidar, to a few centimeters, and measures the last bit to the table directly.

Tests
-----

.. code:: bash

    # The calculations. This needs no simulator
    python3 ~/PegasusSimulator/tests/test_warehouse.py

    # The ground robot, the lidar and the arm in Isaac Sim
    isaac_run ~/PegasusSimulator/tests/test_robots.py

Both should end with ``OK``.

The programs on this page were tested with ROS 2 Jazzy and Lyrical on a machine without a graphics card. The window of Isaac Sim, the images
of the camera, and how fast it runs on a graphics card were not tested yet.

If something goes wrong
-----------------------

``There is no sign of Nav2``, or of a robot
    The second terminal was started before the robots stood in the warehouse, it uses another version of ROS 2 than the simulator, or a
    package from *Install* is missing.

``ros2 topic`` prints a long error
    Run ``ros2 daemon stop``. This is needed after switching between Jazzy and Lyrical.

``The simulation stands still``
    Isaac Sim was closed, or its *Stop* or *Pause* button was pressed.

``The loading arm can't reach a place``
    The parcels are on the other table already. Press *Stop* and *Play* before you start the mission again.

It is slow, or graphics memory runs out
    Use the world *Warehouse* as above, close RViz, and see
    `If graphics memory runs out <https://github.com/omar55221/PegasusSimulator/blob/warehouse-team-6.3/docs/source/setup/testing_isaac_sim_6_3.rst#if-graphics-memory-runs-out>`__.
