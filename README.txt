new terminal:spawn robot in gazebo
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py 

new terminal:run navigation stack in RVIZ2 and load saved map
ros2 launch turtlebot3_navigation2 navigation2.launch.py map:=$HOME/map.yaml

run python script for waypoints following
python3 ~/follow_waypoints.py ~/waypoints.yaml

spawn obstacle
python3 ~/spawn_obstacle.py -1.0 1.7 box3

