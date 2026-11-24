# Source me: forces ROS 2 (DDS) and Gazebo transport traffic onto the loopback interface so that
# Wi-Fi re-association / IP changes cannot stall recording or replay.
_WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
export CYCLONEDDS_URI="file://$_WS/config/dds/cyclonedds_localhost.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$_WS/config/dds/fastdds_localhost.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$_WS/config/dds/fastdds_localhost.xml"
export GZ_IP=127.0.0.1
export GZ_RELAY=
unset _WS
