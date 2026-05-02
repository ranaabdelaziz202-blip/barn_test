#!/bin/bash
# Source ROS and catkin workspace
source /opt/ros/melodic/setup.bash
source /jackal_ws/devel/setup.bash

# Set venv python on PATH
export PATH="/venv/bin:$PATH"

# Change to repo directory
cd /jackal_ws/src/the-barn-challenge

# Execute the given command with all arguments preserved
exec "$@"
