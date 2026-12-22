#!/bin/bash
set -e

sudo apt-get update && sudo apt-get upgrade --with-new-pkgs -y
sudo apt-get remove -y ros-jazzy-sas-robot-driver-gazebo

cd /root/sas_robot_driver_gazebo_devel
ls .
colcon build
source install/setup.bash
echo "GZ_SIM_SYSTEM_PLUGIN_PATH = $GZ_SIM_SYSTEM_PLUGIN_PATH"

# Verify setup_vendor.sh is installed and callable
SCRIPT="$(ros2 pkg prefix sas_robot_driver_gazebo)/lib/sas_robot_driver_gazebo/setup_vendor.sh"
test -x "$SCRIPT" && echo "PASS: setup_vendor.sh is installed and executable at $SCRIPT" || (echo "FAIL: script not found or not executable" && exit 1)
bash "$SCRIPT" --help 2>&1 || true

# Verify GZ_SIM_RESOURCE_PATH includes local sdf, local vendor, and home vendor
echo "$GZ_SIM_RESOURCE_PATH" | grep -q "sas_robot_driver_gazebo/sdf" && \
  echo "PASS: GZ_SIM_RESOURCE_PATH includes local sdf" || \
  (echo "FAIL: GZ_SIM_RESOURCE_PATH missing local sdf" && exit 1)
echo "$GZ_SIM_RESOURCE_PATH" | grep -q "sas_robot_driver_gazebo/vendor" && \
  echo "PASS: GZ_SIM_RESOURCE_PATH includes local vendor" || \
  (echo "FAIL: GZ_SIM_RESOURCE_PATH missing local vendor" && exit 1)
echo "$GZ_SIM_RESOURCE_PATH" | grep -q ".sas/sas_robot_driver_gazebo/vendor" && \
  echo "PASS: GZ_SIM_RESOURCE_PATH includes home vendor dir" || \
  (echo "FAIL: GZ_SIM_RESOURCE_PATH missing home vendor dir" && exit 1)

# The kinematics of the SDF files, and the nodes, launch files, examples and plugins with a simulation.
colcon test --event-handlers console_direct+
colcon test-result --verbose
