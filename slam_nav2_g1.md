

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
sudo apt install python3-zmq python3-serial python3-transforms3d \
libspdlog-dev libconsole-bridge-dev liborocos-kdl-dev nlohmann-json3-dev liblgpio-dev \
liblttng-ust-dev libgpiod-dev ros-humble-camera-info-manager ros-humble-slam-toolbox \
ros-humble-cartographer ros-humble-cartographer-ros ros-humble-nav2* 'ros-humble-rtabmap*' \
ros-humble-aruco-markers-msgs ros-humble-realsense2-camera ros-dev-tools ros-humble-desktop \
udev git cmake ninja-build build-essential patchelf libboost-serialization-dev libssl-dev libsuitesparse-dev \
libglew-dev libepoxy-dev libjpeg-dev libpng-dev libtiff-dev wget \
libeigen3-dev opencv-spacemit=4.14.0-2bb4
```

### 大脑板子-配置3d雷达

```bash
cd /tmp && wget https://archive.spacemit.com/ros2/prebuilt_libs/bianbu26/opt/fastlio2/fastlio2_ros2-bianbu4-riscv64-20261207.tar.gz
sudo tar -xzf fastlio2_ros2-bianbu4-riscv64-20261207.tar.gz -C /opt
```

### PC

```bash
mkdir ~/visual_ws && cd ~/visual_ws
git clone https://github.com/spacemit-robotics/ros2_visualization.git
source /opt/ros/humble/setup.sh
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 通用

### G1 Fast DDS 共享内存

`config/g1/g1_fastdds.xml` 为每个 DDS 参与者配置 16 MiB 共享内存段，保留 UDPv4 跨机通信。
`scripts/g1/start_odom.sh` 和 `scripts/g1/systemd/g1-realsense.service` 已指定该配置。
手动分步启动时，在大脑板每个相关终端先执行以下命令。

```bash
export ROS_DOMAIN_ID=73
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/spacemit_robot/application/ros2/humanoid/config/g1/g1_fastdds.xml"
```

### 速度控制节点

按 [G1 速度桥说明](README_g1.md#快速开始仅桥接-cmd_vel) 单独准备包含 `endpoint` 与 `navigation_token` 的文件。
下方的 20 秒宽限期仅在语音离线且速度断流时生效。显式发零会交权。人工暂停速度后，先取消旧目标再恢复导航。

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid g1_cmd_vel_bridge.launch.py connection_file:=$HOME/g1_navigation_connection.json control_release_timeout_s:=20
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

可直接运行 `~/spacemit_robot/application/ros2/humanoid/scripts/g1/start_odom.sh`，按 Ctrl+C 一起停止三个节点。
需要分步调试时才执行下面三组命令，避免重复启动。

启动激光雷达

```bash
source /opt/fastlio2_ros2/setup.bash

ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -r __node:=g1_mid360_driver \
  -p user_config_path:=$HOME/spacemit_robot/application/ros2/humanoid/config/g1/MID360_g1_multicast.json \
  -p xfer_format:=1 \
  -p multi_topic:=0 \
  -p data_src:=0 \
  -p publish_freq:=10.0 \
  -p output_data_type:=0 \
  -p frame_id:=livox_frame
```

启动 fastlio2

```bash
source /opt/fastlio2_ros2/setup.bash

ros2 run fast_lio fastlio_mapping --ros-args   --params-file /opt/fastlio2_ros2/install/share/fast_lio/config/mid360.yaml -p pcd_save.pcd_save_en:=false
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
source ~/visual_ws/install/setup.sh
ros2 launch visualization display_g1_rgbd_2d.launch.py
```

## 导航

可通过 [G1 Web 控制台](web/g1/README.md) 管理地图、选择 RPP 或 G1 全向控制器、启动定位与 Nav2、选点导航和查看运行日志。
使用控制台托管启动时，保留相机服务，不要同时在终端重复启动速度桥、固定 TF、里程计、定位和 Nav2。
已分步启动的 ROS 节点也可以直接接入控制台。

相机、tf、里程计一致

可以使用如下的 localization 模式，或者使用上面的 slam 模式动态建图导航

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid g1_rgbd_slam.launch.py localization:=true
```

### nav2

默认使用 RPP。需要自动横移时，给下方命令追加 `controller:=omni`。动态建图导航还需追加
`mapping:=true`。切换前先停止原导航服务。详见 [G1 导航控制器](README_g1.md#选择-g1-导航控制器)。

```bash
source ~/spacemit_robot/output/staging/setup.bash
ros2 launch humanoid g1_rgbd_nav2.launch.py
```

PC可视化

```bash
source ~/visual_ws/install/setup.sh
ros2 launch visualization display_navigation.launch.py
```
