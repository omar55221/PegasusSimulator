#!/bin/bash
# Defines the isaac_run command for Isaac Sim 6.3, installed with pip in a virtual environment (~/isaacsim-venv by default).
# Load it with: source ~/PegasusSimulator/scripts/isaac_run.sh
#
#   isaac_run                                 open Isaac Sim with the Pegasus extension
#   isaac_run my_script.py                    run a Python script with Isaac Sim
#   isaac_run --stream my_script.py           the same, streamed to NVIDIA's WebRTC client instead of opening a window
#   isaac_run --ros lyrical my_script.py      use ROS 2 Lyrical instead of ROS 2 Jazzy
#
# Anything after the script name is passed on to the script and to Isaac Sim.

export ISAACSIM_VENV="${ISAACSIM_VENV:-${HOME}/isaacsim-venv}"
export ISAACSIM_PYTHON="${ISAACSIM_VENV}/bin/python"
PEGASUS_PATH="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/.." && pwd)"

# The body runs in a subshell, so that nothing set here leaks into your terminal
isaac_run() (
    ros="${PEGASUS_ROS_DISTRO:-jazzy}"
    options=()

    while [ $# -gt 0 ]; do
        case "$1" in
            --ros)
                ros="$2"
                shift 2
                ;;
            --stream)
                options+=(--no-window --enable omni.kit.livestream.app --/app/window/hideUi=0 --/app/window/drawMouse=1
                    "--/exts/omni.kit.livestream.app/primaryStream/publicIp=${PUBLIC_IP:-$(curl -s ifconfig.me)}")
                shift
                ;;
            *) break ;;
        esac
    done

    if [ ! -x "$ISAACSIM_PYTHON" ]; then
        echo "Isaac Sim was not found in $ISAACSIM_VENV" >&2
        return 1
    fi
    case "$ros" in
        jazzy | lyrical) ;;
        *)
            echo "Isaac Sim 6.3 works with ROS 2 jazzy or lyrical, not '$ros'" >&2
            return 1
            ;;
    esac

    # Use the ROS 2 libraries that come with Isaac Sim, and hide any ROS 2 installation loaded in this terminal
    isaacsim_path="$("$ISAACSIM_PYTHON" -c 'import importlib.util, os; print(os.path.dirname(importlib.util.find_spec("isaacsim").origin))')"
    unset ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
    export ROS_DISTRO="$ros"
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export LD_LIBRARY_PATH="${isaacsim_path}/exts/isaacsim.ros2.core/${ros}/lib"
    echo "Isaac Sim 6.3 with ROS 2 ${ros}"

    if [ -f "$1" ]; then
        script="$1"
        shift
        "$ISAACSIM_PYTHON" "$script" "$@" "${options[@]}"
    else
        "${ISAACSIM_VENV}/bin/isaacsim" isaacsim.exp.full.kit --ext-folder "${PEGASUS_PATH}/extensions" \
            --enable pegasus.simulator "${options[@]}" "$@"
    fi
)
