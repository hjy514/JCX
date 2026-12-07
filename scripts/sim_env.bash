# Source this in every simulation terminal. Use separate ROS/Gazebo masters.
source /opt/ros/noetic/setup.bash
SIM_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$SIM_WORKSPACE/devel/setup.bash"
export ROS_MASTER_URI="http://127.0.0.1:11321"
export GAZEBO_MASTER_URI="http://127.0.0.1:11355"
export ROS_IP="127.0.0.1"
unset ROS_HOSTNAME
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_PLUGIN_PATH="$SIM_WORKSPACE/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
