

## 基础环境配置

### 大脑板子

```bash
sudo apt install python3-venv python3-pip
```

```bash
pip config set global.index-url https://mirrors.aliyun.com/pypi/simple/
pip config set global.extra-index-url https://git.spacemit.com/api/v4/projects/33/packages/pypi/simple

sudo usermod -aG video $USER
sudo usermod -aG audio $USER
sudo usermod -aG dialout $USER
```

```bash
pip install cuvslam --break-system-packages
```

### 大脑板子-配置3d雷达

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd ./Livox-SDK2/
mkdir build
cd build
cmake .. -DCMAKE_POLICY_VERSION_MINIMUM=3.5 && make -j
sudo make install
sudo ldconfig
```

编译 ros2 包

```bash
mkdir ~/fast_lio_ws && cd ~/fast_lio_ws

git clone https://github.com/chenzhaoqiJM/livox_ros_driver2.git

git clone https://github.com/chenzhaoqiJM/FAST_LIO.git

cd FAST_LIO && git checkout ROS2 && git submodule update --init --recursive && cd ..

source /opt/ros/humble/setup.bash

colcon build
```

### PC

```bash
cd ~
git clone https://gitee.com/chen_zhao_qi/g1_docs.git
cd g1_docs
source /opt/ros/humble/setup.sh
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 通用

### 速度控制节点

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid g1_cmd_vel_bridge.launch.py connection_file:=$HOME/g1_control_connection.json control_release_timeout_s:=20
```

### 键盘控制

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 启动tf节点

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid g1_fact_tf.launch.py
```

或动态TF

```bash
source ~/spacemit_robot/output/staging/setup.bash

ros2 launch humanoid g1_body_tf.launch.py \
  connection_file:=$HOME/g1_control_connection.json \
  state_timeout_s:=0.6
```

### 启动相机

如果已有服务则不重新启动

```bash
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ \
  enable_color:=true enable_depth:=true \
  rgb_camera.color_profile:=640,360,30 \
  depth_module.depth_profile:=640,360,30 \
  align_depth.enable:=true enable_sync:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2
```

### 启动odom节点

```bash
192.168.123.120	# 雷达IP
```

配置网口到同一局域网静态 ip 即可

启动激光雷达

```bash
source ~/fast_lio_ws/install/setup.bash
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -r __node:=g1_mid360_driver \
  -p user_config_path:=/home/bianbu/fast_lio_ws/g1_mid360/MID360_g1_multicast.json \
  -p xfer_format:=1 \
  -p multi_topic:=0 \
  -p data_src:=0 \
  -p publish_freq:=10.0 \
  -p output_data_type:=0 \
  -p frame_id:=livox_frame
```

启动 fastlio2

```bash
source ~/fast_lio_ws/install/setup.bash

ros2 run fast_lio fastlio_mapping --ros-args   --params-file /home/bianbu/fast_lio_ws/install/fast_lio/share/fast_lio/config/mid360.yaml   -p pcd_save.pcd_save_en:=false
```

转平面里程计

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid fastlio_odom.launch.py
```

## 建图

### slam节点

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid g1_rgbd_slam.launch.py
```

PC 可视化

```bash
source ~/g1_docs/install/setup.sh
ros2 launch visualization display_g1_rgbd_2d.launch.py
```

## 导航

相机、tf、里程计一致

可以使用如下的 localization 模式，或者使用上面的 slam 模式动态建图导航

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid g1_rgbd_slam.launch.py localization:=true
```

### nav2

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid g1_rgbd_nav2.launch.py
```

PC可视化

```bash
source ~/g1_docs/install/setup.sh
ros2 launch visualization display_navigation.launch.py
```
