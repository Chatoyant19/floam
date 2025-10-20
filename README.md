# Special Statement 
This work is based on https://github.com/wh200720041/floam.git.

On this basis, **update ROS1 to ROS2**.

# FLOAM-ROS2
## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS**
Ubuntu 64-bit 24.04.

ROS Jazzy. [ROS Installation](http://wiki.ros.org/ROS/Installation)

### 1.2. **Ceres Solver**
Ceres 2.0.0

### 1.3. **PCL**
Follow [PCL Installation](http://www.pointclouds.org/downloads/linux.html).

## 2. Build 
### 2.1 Clone repository:
```
    cd ~/floam_ws/src
    git clone https://github.com/Chatoyant19/floam_ros2.git
    cd ..
    colcon build
    source install/setup.bash
```
### 2.2 Download test rosbag
Download [KITTI sequence 05](https://drive.google.com/file/d/1eyO0Io3lX2z-yYsfGHawMKZa5Z0uYJ0W/view?usp=sharing) or [KITTI sequence 07](https://drive.google.com/file/d/1_qUfwUw88rEKitUpt1kjswv7Cv4GPs0b/view?usp=sharing)

Convert ros1 bag to ros2 bag
```
    rosbags-convert --src example.bag --dst ros2_bagdir
```

### 2.3 Launch ROS
```
    ros2 launch floam_ros2 floam.launch.py
```
if you would like to create the map at the same time, you can run (more cpu cost)
```
    ros2 launch floam_ros2 floam_mapping.launch.py
```

Play the bag file in another terminal.
```
ros2 bag play ~/datasets/2011_09_30_0018/2011_09_30_0018.db3
```

If the mapping process is slow, you may wish to change the rosbag speed by replacing "--clock -r 0.5" with "--clock -r 0.2", or you can change the map publish frequency manually (default is 10 Hz)


___________************************************************************************************___________


## 3. Test on other datasets
You may wish to test FLOAM on your own platform and sensor such as VLP-16
You can install the velodyne sensor driver by 
```
sudo apt-get install ros-noetic-velodyne-pointcloud
```
launch floam for your own velodyne sensor
```
    roslaunch floam floam_velodyne.launch
```
If you are using HDL-32 or other sensor, please change the scan_line in the launch file 


## 5.Acknowledgements
Thanks for [A-LOAM](https://github.com/HKUST-Aerial-Robotics/A-LOAM) and LOAM(J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time) and [LOAM_NOTED](https://github.com/cuitaixiang/LOAM_NOTED).


## 6. Citation
If you use this work for your research, you may want to cite
```
@inproceedings{wang2021,
  author={H. {Wang} and C. {Wang} and C. {Chen} and L. {Xie}},
  booktitle={2021 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)}, 
  title={F-LOAM : Fast LiDAR Odometry and Mapping}, 
  year={2020},
  volume={},
  number={}
}
```

# TODO
