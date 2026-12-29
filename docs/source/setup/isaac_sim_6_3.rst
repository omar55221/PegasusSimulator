Isaac Sim 6.3 with ROS 2 Jazzy or Lyrical
=========================================

This version of the Pegasus Simulator runs on Isaac Sim 6.3, on Ubuntu 24.04. It does not work with older versions of Isaac Sim.

.. note::

    Isaac Sim 6.3 no longer supports Ubuntu 22.04 or ROS 2 Humble.

Installing
----------

.. code:: bash

    # Isaac Sim 6.3, in its own Python 3.12 environment
    sudo apt update
    sudo apt install -y git curl python3-venv build-essential libatomic1 libegl1 libgl1 libglu1-mesa libgomp1 libsm6 libxi6 libxrandr2 libxt6
    python3 -m venv ~/isaacsim-venv
    ~/isaacsim-venv/bin/pip install "isaacsim[all,extscache]==6.3.0.0" --extra-index-url https://pypi.nvidia.com

    # Pegasus Simulator
    ~/isaacsim-venv/bin/pip install --editable ~/PegasusSimulator/extensions/pegasus.simulator

    # The isaac_run command
    echo 'source ~/PegasusSimulator/scripts/isaac_run.sh' >> ~/.bashrc
    source ~/.bashrc

The first time that you start Isaac Sim, it asks you to accept the NVIDIA license agreement.

Running
-------

.. code:: bash

    # Open Isaac Sim with the Pegasus extension
    isaac_run

    # Run an example
    isaac_run ~/PegasusSimulator/examples/4_python_single_vehicle.py

    # Run an example on a machine without a screen, and watch it with the Isaac Sim WebRTC Streaming Client
    isaac_run --stream ~/PegasusSimulator/examples/4_python_single_vehicle.py

The stream uses ports 49100 (TCP) and 47998 (UDP). It has no password, so on a cloud machine open them only for your own IP address.
Set ``PUBLIC_IP`` if ``isaac_run`` does not find the right address of the machine by itself.

Choosing the ROS 2 distribution
-------------------------------

Isaac Sim 6.3 comes with the libraries of both ROS 2 distributions, so you do not need to install ROS 2 to run the simulator.
``isaac_run`` uses Jazzy unless you ask for Lyrical:

.. code:: bash

    isaac_run --ros lyrical ~/PegasusSimulator/examples/3_ros2_single_vehicle.py

    # Or make Lyrical the default
    echo 'export PEGASUS_ROS_DISTRO=lyrical' >> ~/.bashrc

The ROS 2 nodes that talk to the simulator should use the same distribution. If you have both on one machine, run
``ros2 daemon stop`` when you switch from one to the other.

PX4-Autopilot 1.14.3 on Ubuntu 24.04
------------------------------------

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
