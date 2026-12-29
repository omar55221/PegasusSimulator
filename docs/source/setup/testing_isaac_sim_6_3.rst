Testing the Isaac Sim 6.3 version
=================================

These tests show step by step that the `installation <https://github.com/omar55221/PegasusSimulator/blob/isaacsim-6.3/docs/source/setup/isaac_sim_6_3.rst>`__ works. Flight, PX4, ROS 2 and the autopilot were tested on a
machine without a graphics card. The window, the camera images, the lidar points and the stream need the card and were not tested yet, so
look at them first.

Every test starts from a terminal on the machine with the graphics card. To end one, press Ctrl+C in its terminal, twice if needed. Wait
until the window is gone before you start the next one. On a machine without a screen, add ``--stream`` after ``isaac_run``.

1. Isaac Sim opens
------------------

.. code:: bash

    isaac_run

The first start asks in the terminal whether you accept the NVIDIA license agreement, and then takes several minutes. You should see the
Isaac Sim window with a *Pegasus Simulator* panel.

Run ``nvidia-smi`` in a second terminal to see how much graphics memory is used. The rest is what is left for worlds, vehicles and sensors.

2. A vehicle flies its route
----------------------------

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/4_python_single_vehicle.py

The vehicle should take off by itself and fly steep, fast curves for about 8 seconds, up to 8 m high. This test uses neither PX4 nor ROS 2.

3. PX4 with QGroundControl
--------------------------

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/1_px4_single_vehicle.py

    # In a second terminal
    ~/QGroundControl.AppImage

#. On the first start, close the message about serial devices and the settings window. A simulation needs neither.
#. Wait until the map shows the vehicle in Lisbon. QGroundControl connects by itself.
#. Click *Takeoff* on the left. Then press the *Takeoff* button at the top and hold it until the vehicle rises.
#. Land the same way with *Land*.

The top bar can say *Not Ready* the whole time. The take-off works anyway.

4. Camera and lidar
-------------------

This makes a copy of example 8 with a lidar and smaller camera images, and starts it:

.. code:: bash

    cd ~/PegasusSimulator/examples
    sed 's/\[MonocularCamera("camera", config={"update_rate": 60.0})\]/[MonocularCamera("camera", config={"resolution": (640, 480)}), Lidar("lidar")]/' 8_camera_vehicle.py > camera_lidar_test.py
    isaac_run camera_lidar_test.py

Check in a second terminal that both sensors send data. Run the commands one at a time and stop each with Ctrl+C. Each should print a
rate, for the camera up to 30 per second.

.. code:: bash

    ros2 topic hz /drone1/camera/color/image_raw
    ros2 topic hz /drone1/lidar/pointcloud

Then look at the data:

- Camera: run ``ros2 run rqt_image_view rqt_image_view`` and choose ``/drone1/camera/color/image_raw``.
- Lidar: run ``rviz2``, set *Fixed Frame* to ``lidar``, then click *Add*, *By topic* and ``/drone1/lidar/pointcloud``.

5. The autopilot
----------------

.. code:: bash

    ros2 launch pegasus_isaac isaac.launch.py world:="Curved Gridroom"

    # In a second, maximized terminal, when the vehicle stands in the room
    ros2 run pegasus_console pegasus_console

On a machine without a screen, add ``stream:=true`` to the first command. Isaac Sim cannot ask about its license under ``ros2 launch``, so
start ``isaac_run`` once by itself before.

Use the mouse on the buttons under *Autopilot Control*:

#. Click *Arm* and right after it *Takeoff*. The vehicle climbs to 1 m.
#. Type 2, 1 and -2 into X, Y and Z under *Set Waypoint*. **Press Enter after each number.** Otherwise the console sends 0, 0, 0 and the
   vehicle flies into the ground.
#. Click *Set Waypoint*, then *Go to Waypoint*. *Position* on the left should end near 2, 1, -2. Heights count downwards, so -2 is 2 m up.
#. Click *Land*.

Its camera sends ``/drone1/camera/rgb``, ``/drone1/camera/depth`` and ``/drone1/camera/depth_pcl``. It looks forward.

6. Five vehicles
----------------

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/2_px4_multi_vehicle.py

Five vehicles should stand in a row, each with its own PX4, and QGroundControl should list all five. To find the limit of your machine,
change ``range(5)`` in the file and watch the frame rate: in the viewport's eye menu, turn on *Heads Up Display* and *FPS*. 60 is real time
and 30 is half speed.

7. People
---------

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/9_people.py

One person should walk in a circle and another one straight away from the vehicle.

If graphics memory runs out
---------------------------

This can happen on a card with 8 GB. Isaac Sim may just close, without a clear message. Watch the memory with ``watch -n 1 nvidia-smi``, and
work down this list:

#. Close the browser and every other program that ``nvidia-smi`` lists.
#. Use a simple world, such as ``Curved Gridroom``, ``Default Environment`` or ``Flat Plane``. The warehouses, ``Office`` and ``Hospital``
   hold far more objects and textures.
#. Make the camera images smaller. Examples 3, 8 and 9 use 1920 x 1200 unless you change the settings of the camera to
   ``config={"resolution": (640, 480)}``.
#. Give textures less room.
   `The default <https://docs.isaacsim.omniverse.nvidia.com/6.3.0/reference_material/sim_performance_optimization_handbook.html>`__ is 60% of
   the memory of the card. This sets it to 30%, and it works after any ``isaac_run`` command:

.. code:: bash

    isaac_run ~/PegasusSimulator/examples/1_px4_single_vehicle.py --/rtx-transient/resourcemanager/texturestreaming/memoryBudget=0.3

Common problems
---------------

``nvidia-smi`` cannot talk to the driver
    Restart. If it stays, repeat the driver commands from the `installation <https://github.com/omar55221/PegasusSimulator/blob/isaacsim-6.3/docs/source/setup/isaac_sim_6_3.rst#nvidia-driver>`__.

The window of Isaac Sim stays black, or it closes at the start
    On a laptop, check that ``prime-select query`` answers ``nvidia``. Then log out and choose *Ubuntu on Xorg* with the gear on the login
    screen.

``Address already in use``, or PX4 does not connect
    An earlier simulator is still running. Stop it with ``pkill -f isaacsim-venv`` and ``pkill -x px4``.

*Arm* does nothing, and the launch terminal says ``heartbeats timed out`` or ``Battery unhealthy``
    The simulation ran too slowly. Stop the launch, close other programs and start it again.

RViz2 shows black images
    Turn off *TF* under *Displays*. This is a
    `known issue <https://docs.isaacsim.omniverse.nvidia.com/6.3.0/overview/known_issues.html>`__ of Isaac Sim 6.3.

``colcon build`` stops with ``Killed``
    The RAM is full. Run it again with ``taskset -c 0-3`` in front.

``ros2 topic list`` shows no ``/drone1`` topics
    Run ``ros2 daemon stop`` and try again. ``echo $ROS_DISTRO`` must answer ``jazzy``.
