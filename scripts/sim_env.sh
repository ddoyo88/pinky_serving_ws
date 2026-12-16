# source scripts/sim_env.sh — simulation-only DDS (loopback). Use in every terminal of a sim session.
# Needed when Wi-Fi is off or ~/cyclonedds.xml names an interface that does not exist.
_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$_ws/config/dds/cyclonedds_lo.xml"
source /opt/ros/jazzy/setup.bash
source "$_ws/install/setup.bash"
echo "[sim_env] DDS loopback only (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0})"
unset _ws
