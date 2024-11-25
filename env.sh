# Source me: ROS 2 Humble + this project's workspace + project venv (python 3.10, --system-site-packages,
# pinned requirements.txt). The venv's python is first on PATH so colcon writes it into the node shebangs
# (the nodes need onnxruntime/vqf); /usr/bin next so ament finds the system tools (empy etc.), see PROGRESS.md.
EH_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export EH_ROOT
export PATH="$EH_ROOT/.venv/bin:/usr/bin:$PATH"
source /opt/ros/humble/setup.bash
[ -f "$EH_ROOT/ws/install/setup.bash" ] && source "$EH_ROOT/ws/install/setup.bash"
export RCUTILS_COLORIZED_OUTPUT=0
export ROS_LOCALHOST_ONLY=1
