#!/bin/bash
# Source script for baige_ws_test workspace
# This script sources the workspace so that ur5_description, robotiq_description, and ur_moveit_config are available

source /opt/ros/humble/setup.bash
source ~/baige_ws_test/install/setup.bash

echo "baige_ws_test workspace sourced successfully!"
echo "Available packages:"
echo "  - ur5_description"
echo "  - robotiq_description"
echo "  - ur_moveit_config"
