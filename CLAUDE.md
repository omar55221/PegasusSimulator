# Pegasus Simulator on Isaac Sim 6.3

This fork runs Pegasus Simulator on Isaac Sim 6.3 with ROS 2 Jazzy or Lyrical on Ubuntu 24.04. The goal is to test it on a machine with an NVIDIA RTX card and to fly it with the Pegasus GNC autopilot.

Check what this machine already has, and continue from the first step that isn't done:

1. Install: `docs/source/setup/isaac_sim_6_3.rst` (driver, Isaac Sim, PX4, ROS 2 and the autopilot, what changed in the code)
2. Test: `docs/source/setup/testing_isaac_sim_6_3.rst` (seven tests with the expected results, low graphics memory, common problems)

## Where everything belongs

| Part | Source | Folder |
| - | - | - |
| Simulator | branch `isaacsim-6.3` of https://github.com/omar55221/PegasusSimulator | `~/PegasusSimulator` |
| Isaac Sim 6.3 | pip, Python 3.12 | `~/isaacsim-venv` |
| PX4 1.14.3 | https://github.com/PX4/PX4-Autopilot, tag `v1.14.3` | `~/PX4-Autopilot` |
| Autopilot (GNC) | https://github.com/PegasusResearch/pegasus | `~/pegasus/src/pegasus` |
| Autopilot libraries | https://github.com/PegasusResearch/pegasus_external | `~/pegasus_external/src` |
| Link between autopilot and simulator | branch `pegasus_isaac-6.3` of the same fork | `~/pegasus/src/pegasus_isaac` |

`pegasus_isaac-6.3` has its own history. Never merge it into the other branches.

## Status

Tested without a graphics card, by stepping the simulator:

- The vehicle flies the same route as Pegasus 5.1 on Isaac Sim 5.1, at most 6 mm apart.
- ROS 2 topics and motor commands work with Jazzy and Lyrical.
- PX4 takes off, hovers and lands, also with QGroundControl's buttons. All five vehicles of example 2 report to QGroundControl. Walking people work.
- The autopilot takes off, reaches a waypoint, flies a circle and lands. The console's buttons work with the mouse.

Not tested yet: the picture in the window and in the stream, camera images, lidar points and ArduPilot (example 11).

## Easy to get wrong

- `isaac_run` is a shell function from `scripts/isaac_run.sh`. In a non-interactive shell, source that file first.
- Scripts must import `SimulationApp` from `isaacsim` before `carb` or any other Isaac Sim module.
- People only walk on a stage opened after `omni.anim.graph.core` is enabled. See the first lines of `examples/9_people.py`.
- Isaac Sim 6.0 to 6.3 makes all physics callbacks of the `World` call the last one that was added. `pegasus_interface.py` corrects this. Without it, vehicles never move.
- Isaac Sim's `Camera` takes its orientation as w, x, y, z. SciPy's `as_quat()` returns x, y, z, w.
- The autopilot uses NED coordinates, so 2 m up is `z = -2`. It stays in `TakeoffMode` until you choose another mode.
- Isaac Sim 6.3 refuses NVIDIA drivers up to 550.90, 570 up to 570.169 and 575 up to 575.64. GPUs without RT cores (A100, H100) don't work.

## Rules

- Isaac Sim asks to accept NVIDIA's license on its first start. The user answers that question. Don't set `OMNI_KIT_ACCEPT_EULA` for them. The question can't be answered in a command that you run or under `ros2 launch`, so ask the user to run `isaac_run` once in their own terminal (`isaac_run --stream` without a screen).
- The stream has no password. Open its ports only for the user's own IP address.
- Ask before you push to GitHub, change the graphics driver or change anything that costs money.
- The autopilot and `pegasus_isaac` are licensed for non-commercial, non-military use only.
