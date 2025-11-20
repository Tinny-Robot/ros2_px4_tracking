#!/bin/bash

# Takeoff
echo "Publishing local setpoint for the drone ..."
ros2 topic pub --once /setpoint/local_pos geometry_msgs/msg/Point "{x: 0.0, y: 0.0, z: 4.0}"

# Bring camera down
echo "Bringing camera down ..."
ros2 topic pub --once /mavros/mount_control/command mavros_msgs/msg/MountControl "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''}, mode: 2, pitch: -90.0, roll: 0.0, yaw: 0.0, altitude: 0.0, latitude: 0.0, longitude: 0.0}"


# Arm and set OFFBOARD mode
echo "Arming and setting OFFBOARD mode ..."
ros2 service call /arm_and_offboard std_srvs/srv/Empty "{}"

# Give some time for the drone to go over the tag
echo "Sleeping 5 seconds to give the drone time to takeoff"
sleep 5

# Move the Husky
echo "Moving the Husky ..."
ros2 topic pub -r 10 /husky_velocity_controller/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.4}}"