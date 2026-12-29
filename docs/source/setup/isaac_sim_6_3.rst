Isaac Sim 6.3 with ROS 2 Jazzy or Lyrical
=========================================

This version of the Pegasus Simulator runs on Isaac Sim 6.3, on Ubuntu 24.04. It does not work with older versions of Isaac Sim.

.. note::

    Isaac Sim 6.3 no longer supports Ubuntu 22.04 or ROS 2 Humble.

NVIDIA's `minimum for Isaac Sim 6.3 <https://docs.isaacsim.omniverse.nvidia.com/6.3.0/installation/requirements.html>`__ is a graphics
card with RT cores and 16 GB of memory, and 32 GB of RAM. With less, start with one vehicle in a simple scene, and see
`If graphics memory runs out <https://github.com/omar55221/PegasusSimulator/blob/isaacsim-6.3/docs/source/setup/testing_isaac_sim_6_3.rst#if-graphics-memory-runs-out>`__.
Keep 80 GB of disk space free for everything on this page.

NVIDIA driver
-------------

Skip this step if ``nvidia-smi`` already shows your card and a driver that Isaac Sim accepts, as on most cloud machines.

NVIDIA tested Isaac Sim 6.3 with driver 595.58.03. Name this series yourself, because Ubuntu picks a newer one for RTX 50 cards:

.. code:: bash

    sudo apt update && sudo apt full-upgrade -y
    sudo ubuntu-drivers install nvidia:595-open
    sudo prime-select nvidia    # only for laptops with two graphics chips
    sudo reboot

Without ``prime-select``, a laptop with two graphics chips can open Isaac Sim, Gazebo or RViz2 on the slower one.
``sudo prime-select on-demand`` switches back and saves battery.

With 16 GB of RAM, also add a swap file, so that Isaac Sim does not get killed when the memory is full:

.. code:: bash

    sudo fallocate -l 16G /swapfile2
    sudo chmod 600 /swapfile2
    sudo mkswap /swapfile2
    sudo swapon /swapfile2
    echo '/swapfile2 none swap sw 0 0' | sudo tee -a /etc/fstab

Isaac Sim and the Pegasus Simulator
-----------------------------------

Isaac Sim gets its own Python 3.12 environment. It downloads about 11.5 GB and takes 25 GB on the disk.

.. code:: bash

    sudo apt update
    sudo apt install -y git curl python3-venv build-essential libatomic1 libegl1 libgl1 libglu1-mesa libgomp1 libsm6 libxi6 libxrandr2 libxt6
    python3 -m venv ~/isaacsim-venv
    ~/isaacsim-venv/bin/pip install --no-cache-dir "isaacsim[all,extscache]==6.3.0.0" --extra-index-url https://pypi.nvidia.com

    # Pegasus Simulator
    git clone -b isaacsim-6.3 https://github.com/omar55221/PegasusSimulator.git ~/PegasusSimulator
    ~/isaacsim-venv/bin/pip install -e ~/PegasusSimulator/extensions/pegasus.simulator

    # The isaac_run command
    echo 'source ~/PegasusSimulator/scripts/isaac_run.sh' >> ~/.bashrc
    source ~/.bashrc

The first time that you start Isaac Sim, it asks in the terminal whether you accept the NVIDIA license agreement.

PX4-Autopilot 1.14.3
--------------------

The PX4 setup script of this version was made for Ubuntu 22.04. On Ubuntu 24.04, build PX4 like this:

.. code:: bash

    sudo apt install -y make cmake ninja-build g++-11
    python3 -m venv ~/px4-venv
    source ~/px4-venv/bin/activate
    pip install kconfiglib jinja2 "empy==3.3.4" jsonschema pyros-genmsg packaging toml numpy future pyyaml
    git clone -b v1.14.3 --recurse-submodules https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
    cd ~/PX4-Autopilot
    CC=gcc-11 CXX=g++-11 make px4_sitl_default
    deactivate

Pegasus starts PX4 by itself. To fly it by hand, get
`QGroundControl <https://docs.qgroundcontrol.com/Stable_V5.0/en/qgc-user-guide/getting_started/download_and_install.html>`__:

.. code:: bash

    sudo apt install -y gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl libfuse2t64 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor-dev
    curl -L -o ~/QGroundControl.AppImage https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl-x86_64.AppImage
    chmod +x ~/QGroundControl.AppImage

ROS 2 Jazzy and the Pegasus autopilot
-------------------------------------

This step is optional. The simulator brings its own ROS 2 libraries, but you need ROS 2 to look at its topics, and for the
`Pegasus GNC autopilot <https://github.com/PegasusResearch/pegasus>`__.

.. code:: bash

    # ROS 2 Jazzy with RViz2
    sudo apt install -y software-properties-common curl
    sudo add-apt-repository -y universe
    V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
    curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.noble_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
    sudo apt update
    sudo apt install -y ros-jazzy-desktop ros-jazzy-rqt-image-view python3-colcon-common-extensions python3-pip
    source /opt/ros/jazzy/setup.bash

    # The libraries of the autopilot
    git clone https://github.com/PegasusResearch/pegasus_external.git ~/pegasus_external/src
    cd ~/pegasus_external
    colcon build --symlink-install --packages-select mavsdk_vendor vrpn_vendor
    source install/setup.bash

    # The autopilot, and the package that starts it together with the simulator
    git clone --recursive https://github.com/PegasusResearch/pegasus.git ~/pegasus/src/pegasus
    git clone -b pegasus_isaac-6.3 https://github.com/omar55221/PegasusSimulator.git ~/pegasus/src/pegasus_isaac
    cd ~/pegasus
    colcon build --symlink-install --packages-skip xrce_interface

    echo 'source ~/pegasus/install/setup.bash' >> ~/.bashrc
    source ~/.bashrc

These commands leave out a few packages that do not build on Ubuntu 24.04. The simulation does not use them.

With 16 GB of RAM, write ``taskset -c 0-7`` in front of both ``colcon build`` commands. Then at most eight compilers run at once, because
one of them can need 1.8 GB.

Running
-------

.. code:: bash

    # Open Isaac Sim with the Pegasus extension
    isaac_run

    # Run an example
    isaac_run ~/PegasusSimulator/examples/4_python_single_vehicle.py

    # Run an example on a machine without a screen, and watch it with the Isaac Sim WebRTC Streaming Client
    isaac_run --stream ~/PegasusSimulator/examples/4_python_single_vehicle.py

`Testing the Isaac Sim 6.3 version <https://github.com/omar55221/PegasusSimulator/blob/isaacsim-6.3/docs/source/setup/testing_isaac_sim_6_3.rst>`__ goes through the most important examples, with what you
should see.

The stream uses ports 49100 (TCP) and 47998 (UDP). It has no password, so on a cloud machine open them only for your own IP address.
Set ``PUBLIC_IP`` if ``isaac_run`` does not find the right address of the machine by itself.

Choosing the ROS 2 distribution
-------------------------------

Isaac Sim 6.3 comes with the libraries of both ROS 2 distributions. ``isaac_run`` uses Jazzy unless you ask for Lyrical:

.. code:: bash

    isaac_run --ros lyrical ~/PegasusSimulator/examples/3_ros2_single_vehicle.py

    # Or make Lyrical the default
    echo 'export PEGASUS_ROS_DISTRO=lyrical' >> ~/.bashrc

The ROS 2 nodes that talk to the simulator should use the same distribution. If you have both on one machine, run
``ros2 daemon stop`` when you switch from one to the other.

Moving your own scripts to this version
---------------------------------------

- Import ``SimulationApp`` from ``isaacsim`` before ``carb`` and every other Isaac Sim module.
- Replace ``omni.isaac.core`` with ``isaacsim.core.api``, for example ``from isaacsim.core.api.world import World``.
- If your scene has people, enable ``omni.anim.graph.core`` and open a new stage before you create the world, as in
  ``examples/9_people.py``. Otherwise they stand still.

What changed in the code
------------------------

- The ``omni.isaac.*`` modules were replaced by the ``isaacsim.*`` ones.
- The ``omni.isaac.dynamic_control`` extension no longer exists. ``pegasus.simulator.logic.physics_interface`` replaces it, and is
  built on ``omni.physics.tensors``.
- The attitude of the vehicles is now read from the physics engine instead of the USD stage.
- ``pegasus_interface.py`` corrects a mistake in Isaac Sim 6.0 to 6.3. Every time the simulation starts, Isaac Sim makes all the
  physics callbacks of the ``World`` call the last one that was added. Without the correction, vehicles never move.
- ``Person`` no longer needs the ``isaacsim.replicator.agent.core`` extension, so installing Pegasus no longer changes the files of
  Isaac Sim.

These problems were already there in Pegasus 5.1.0, and are fixed as well:

- All four ROS 2 motor topics (``control/rotor0/ref`` to ``control/rotor3/ref``) controlled the last motor. Each one now controls its own.
- PX4 received its first sensor data while the vehicle was still dropping onto the ground. Its attitude estimate then often started
  wrong, and it refused to arm. It now receives data one second after the start, when the vehicle has settled.
- Examples 8 and 9 looked for PX4 in a fixed folder. They now use the ``px4_dir`` of the Pegasus configuration, like the others.
- The camera of ``ROS2CameraGraph`` looked backwards, at the vehicle itself. It now looks forward.
- ``Lidar("lidar")`` stopped with an error unless its settings were wrapped in a second dictionary. It now works without any settings.
