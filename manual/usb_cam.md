
## Setup
Install ros2 packages
```bash
sudo apt install ros-${ROS_DISTRO}-camera-calibration-parsers ros-${ROS_DISTRO}-camera-info-manager ros-${ROS_DISTRO}-launch-testing-ament-cmake ros-${ROS_DISTRO}-usb-cam ros-${ROS_DISTRO}-image-pipeline ros-${ROS_DISTRO}-launch-testing-ament-cmake ros-${ROS_DISTRO}-v4l2-camera
```

### Camera calibration

カメラを起動
```bash
ros2 run usb_cam usb_cam_node_exe
```
キャリブレーションを実行
```bash
ros2 run camera_calibration cameracalibrator --size 6x9 --square 0.03 --ros-args -r image:=/image_raw
```
`--size`: チェスボードの交点の数
`--square`: チェスボードの1マスの大きさ（単位はメートル）
`image`: input image topic

- [camera_calibration](https://docs.ros.org/en/kilted/p/camera_calibration/index.html)
- [ROS 2 カメラのキャリブレーション方法の紹介](https://rt-net.jp/humanoid/archives/5242)
- [usb_cam](https://index.ros.org/p/usb_cam/)