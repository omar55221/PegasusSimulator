# Pegasus Isaac

A ROS 2 package where we define the launch files for starting a simulation using Isaac Sim and Pegasus Simulator, together with the [Pegasus GNC](https://github.com/PegasusResearch/pegasus) autopilot.

This branch works with Isaac Sim 6.3 and ROS 2 Jazzy or Lyrical on Ubuntu 24.04. It needs the branch [`isaacsim-6.3`](https://github.com/omar55221/PegasusSimulator/tree/isaacsim-6.3) of the simulator.

## Installation

[This page](https://github.com/omar55221/PegasusSimulator/blob/isaacsim-6.3/docs/source/setup/isaac_sim_6_3.rst) installs everything in the right order: the NVIDIA driver, Isaac Sim, the simulator, PX4, ROS 2, the autopilot and this package.

To add only this package to a workspace that already has the autopilot:

```bash
git clone -b pegasus_isaac-6.3 https://github.com/omar55221/PegasusSimulator.git ~/pegasus/src/pegasus_isaac
cd ~/pegasus
colcon build --symlink-install --packages-select pegasus_isaac
```

## Usage

Start `isaac_run` once by itself before the first launch, because Isaac Sim asks about its license and can't do that under `ros2 launch`.

```bash
source ~/pegasus/install/setup.bash
ros2 launch pegasus_isaac isaac.launch.py world:="Curved Gridroom"
```

This starts Isaac Sim with one Iris, PX4 and the autopilot. Fly it from a second terminal:

```bash
ros2 run pegasus_console pegasus_console
```

In the console, press Enter after each waypoint number. Otherwise it sends 0, 0, 0 and the vehicle flies into the ground. The [test page](https://github.com/omar55221/PegasusSimulator/blob/isaacsim-6.3/docs/source/setup/testing_isaac_sim_6_3.rst) has a first flight step by step.

| Argument | Default | Meaning |
| - | - | - |
| `world` | `Warehouse` | The world to load. `Curved Gridroom` needs much less graphics memory. |
| `stream` | `false` | `true` streams the simulator instead of opening a window, for machines without a screen |
| `pegasus_simulator` | `~/PegasusSimulator` | Where the Pegasus Simulator is installed |
| `config` | `isaac_px4.py` | The simulation script to run |
| `config_dir` | the `config` folder of this package | Where that script is |

The vehicle's camera publishes `/drone1/camera/rgb`, `/drone1/camera/depth`, `/drone1/camera/depth_pcl` and `/drone1/camera/camera_info`.

# Developer Team 

* [Marcelo Jacinto](https://github.com/MarceloJacinto)
