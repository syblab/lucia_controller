## ukf_localization Debug

ros2 bag play
```bash
ros2 bag play ~/ros2_ws/rosbag/rosbag2_2026_08_31-15_36_06/ --topics /odom /tf /tf_static /camera/gyro_accel/sample /camera/color/image_raw/compressed --clock
```
robot description
```bash
ros2 launch lucia_description lucia_state_publisher.launch.py
```
ukf_localization
```bash
ros2 launch lucia_controller ukf_localization.launch.py
```