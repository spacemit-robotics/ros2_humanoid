# Unitree G1 人形机器人 ROS2 控制

## 项目简介

`humanoid` 将 ROS2 `/cmd_vel` 接入 G1 的 native 运控链路，并提供实机腰部、
IMU 姿态动态 TF、D435i 安装 TF，以及 RGBD 建图和导航启动配置。
LingLong 的导航桥接、语音动作和头部 TF 说明见
[README_linglong.md](README_linglong.md)。
Hiking 深度、RealSense 桥接及时间同步脚本见 [G1 脚本说明](scripts/g1/README.md)。

- `g1_cmd_vel_bridge_node`：通过公开的 `operator_client` 接口，在已有 RL 状态下
  申请控制权并转发速度，不切换机器人状态或策略。
- `g1_fact_tf.launch.py`：按 G1 `rev_1_0` 模型发布固定机体姿态和 D435i 安装 TF，
  不包含雷达；RealSense 驱动负责相机内部 TF。
- `g1_body_tf_node` / `g1_body_tf.launch.py`：只读订阅远程 operator 反馈，按腰部
  关节反馈和 pelvis IMU 姿态发布动态 TF，相机安装外参为静态 TF。
- `g1_rgbd_slam.launch.py`：启动 RTAB-Map 建图／定位、深度点云及地面／障碍物分割。
- `g1_rgbd_nav2.launch.py`：启动 Nav2，可选 RPP 纯追踪或 G1 全向控制器。
- `fastlio_odom_converter_node` / `fastlio_odom.launch.py`：将 Fast LIO2 `/Odometry`
  转换为平面 `/odom` 和 `odom -> base_footprint` TF。

底层 driver、`control_runtime` 和 RL 策略模型由 native 工程提供；RTAB-Map、Nav2
及 RealSense 驱动需另行安装。本包的 RGBD launch 不启动相机、里程计或 native 运控进程。
完整 MuJoCo RGBD 仿真流程见
[humanoid_mujoco/README_g1.md](../../../middleware/ros2/simulation/humanoid_mujoco/README_g1.md)。

## Fast LIO2 平面里程计转换


```bash
ros2 launch humanoid fastlio_odom.launch.py
# 回放时与其他节点共用 /clock，默认保留输入里程计的测量时间戳
ros2 launch humanoid fastlio_odom.launch.py use_sim_time:=true
# 仅当上游已输出前/左/上（FLU）坐标时关闭坐标转换
ros2 launch humanoid fastlio_odom.launch.py flip_yz:=false
```

此 launch 只启动转换节点；Fast LIO2 和雷达驱动需单独启动并发布
`/Odometry`（`nav_msgs/msg/Odometry`，SensorData QoS）。默认按当前 G1 LIO
安装坐标，将世界和机体坐标轴从前/右/下（FRD）转换为 ROS 前/左/上（FLU）：
`p_out = S * p_in`、`R_out = S * R_in * S^T`，其中 `S = diag(1, -1, -1)`。
然后投影到平面，得到 `x_out = x_in`、`y_out = -y_in`、`yaw_out = -yaw_in`
（角度按周期等价），z 固定为 `0.0`，roll/pitch 为零；不将首帧位姿归零。
位姿协方差的 x/y/yaw 子矩阵同步转换，包括交叉项的符号。
`flip_yz:=false` 保留输入 x、y、yaw，适用于上游已完成坐标转换的情况。
`/odom` 与 TF 始终使用相同时间戳，速度由相邻输入位姿及输入时间戳差分计算，
线速度转换到修正后的 `base_footprint` 坐标系。节点和 launch 的默认参数一致：
`flip_yz=true`、`tf_stamp_source=odometry`；显式设置 `tf_stamp_source:=now`
才改用发布时的节点时钟，正常建图和回放建议保留测量时间戳。

首次采样、时间倒退、输入坐标系变化或采样间隔超过 `max_dt`（默认 `1.0` 秒）
时速度置零，平面速度协方差对角线设为 `1e6`；相同时间戳的重复帧不再发布。
其余参数可在 launch 的 `parameters` 字典中配置，或直接运行节点时通过
`--ros-args -p input_topic:=/Odometry -p output_topic:=/odom` 等参数覆盖。

转换假设完成上述坐标变换后，世界坐标系可作为 `odom`，body/IMU 与
`base_footprint` 在平面内原点重合、方向一致；节点不补偿安装平移或其他旋转外参。
使用前需满足该假设，并确保其他里程计节点不同时发布 `/odom` 和
`odom -> base_footprint`；只需话题时可通过节点参数 `publish_tf:=false` 关闭 TF。

回放含旧 `/odom`、`/tf` 的数据包时，屏蔽包里的旧结果，由本节点重新生成；
保留 `/tf_static` 中的机体和相机外参：

```bash
ros2 bag play /path/to/rgbd_lio_odom_data_u1 --clock \
  --remap /odom:=/odom_recorded /tf:=/tf_recorded
```

## 快速开始：仅桥接 cmd_vel

安装 ROS 2 Humble 后，在 `spacemit_robot` 根目录执行以下命令。
默认 G1 target 没有启用 `application/ros2/humanoid`，执行 `m -R` 会跳过速度桥。
先用 `m -C` 构建 G1 和 `humanoid_common`，再单独编译 ROS 2 包。
升级速度桥时也要先更新并重编 `humanoid_common`，以使用配套的导航控制权接口。

```bash
source build/envsetup.sh
lunch k3-com260-kit-humanoid-unitree-g1
m -C
(cd application/ros2/humanoid && mm --with-deps)
source output/staging/setup.bash  # zsh 使用 setup.zsh
```

终端 1 启动仿真，用 TUI 选择行走策略并手动进入 `RL`，然后按 `U` 释放控制权，
保留 TUI 和仿真进程：

```bash
run_g1.sh --sim
```

终端 2 加载同一环境并启动速度桥接：

```bash
source output/staging/setup.bash
ros2 launch humanoid g1_cmd_vel_bridge.launch.py
# 也可以直接运行：ros2 run humanoid g1_cmd_vel_bridge_node
```

终端 3 发送机器人坐标系中的纵向、横向和转向速度（单位 m/s、m/s、rad/s）：

```bash
source output/staging/setup.bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.2, y: 0.0}, angular: {z: 0.0}}'
```

桥接节点只使用 `operator_client` 的连接、状态查询、控制权租约和速度接口，
不选择策略、不请求状态切换、不确认故障、不触发交互动作，也不调用全局 `Stop()`。
速度限幅由 operator 服务依据当前策略的速度范围执行。

- 仅在反馈在线、HMI 已连接、状态为 `RL`、未启用轨迹播放且没有活动或锁存故障时
  接收速度；其他状态收到的命令直接丢弃，进入 RL 后必须重新发布。
  桥接不检查固定策略名称。
- 只有新的非零速度可以申请控制权。其他客户端持权、语音已授权或导航暂停时丢弃输入。
  语音仅对话时允许导航。速度桥持权时不允许授予语音动作权限。从 TUI 交接时先按 `U`。
- 桥接持权时收到一次显式零速度，就会在下一个发送周期发零并交权。交权期间收到的
  非零速度会被丢弃。交权完成后需要新的非零速度才能重新申请控制权。持续发零不会申请或续租。
- 断流时默认 0.2 秒后停止转发运动。
  已注册语音会话时同时交权。语音离线时保留原有宽限期，期间发零并续租，
  到最后一条有效命令的 5 秒后交权。可用 `cmd_vel_timeout_s` 和 `control_release_timeout_s`
  调整这两个超时，后者必须更大。
- 网页和 Android 可点击“暂停导航速度并接管”。服务沿用原有速度平滑，
  等目标、指令和运控回报速度持续归零至少 200 ms 且反馈有效后放行新运动。RL Gym 零速时仍可能原地踏步。
  人工交权不会自行恢复导航。先取消旧 Nav2 目标、停止旧发布者，交权后点“允许导航”再发新任务。
  暂停期间持续输入的非零速度须先回零或断流超过 `cmd_vel_timeout_s`。
  `Twist` 没有任务编号，无法区分断流后重发的旧目标和新任务。桥接不会主动取消 Nav2 目标。
- launch 默认每秒发送 10 次，单次速度有效期 600 ms；非法数值、退出 RL、故障、
  断线及发送失败都会清除缓存。退出节点时仅清零自身速度并释放自身控制权，
  不请求关机或切换状态。断线后每秒重试连接，重连后等待新的 ROS 命令。
  单次 `NaN` 或 `Inf` 不会锁住后续合法输入，也不能解除接管期间的输入限制。
  直接 `ros2 run` 时，`velocity_ttl_ms` 和 `socket_timeout_ms` 的节点默认值均为
  300 ms；launch 将这两项覆盖为 600 ms。
- 订阅 `geometry_msgs/msg/Twist`，只取 `linear.x/y` 和 `angular.z`；QoS 为
  best effort、volatile、深度 1，兼容可靠和 best effort 发布者。
- `min_angular_velocity` 默认 `0.3 rad/s`，用于原地和行进中的非零转向指令。
  `min_in_place_angular_velocity` 默认 `0.0 rad/s`。当 `linear.x` 和 `linear.y` 都为零时，
  速度桥取两个下限的较大值作为原地转向的最小幅值。补偿保留方向，零输入仍为零。
  例如 G1 RGBD 仿真设置 `min_angular_velocity:=0.0 min_in_place_angular_velocity:=0.3`，
  原地转向时 `-0.1` 补至 `-0.3 rad/s`，行进时 `-0.1 rad/s` 保持不变。
  两项均设为 `0.0` 可关闭补偿。最终速度仍受 native 当前策略的限幅和加速度约束。

查看当前门控状态：

```bash
ros2 topic echo /g1_cmd_vel_bridge/status
```

恢复导航后，若持续输入已停止超过 `cmd_vel_timeout_s`，且其余条件已满足，
`blocked` 会自行变为 `false`。无需先发送速度来刷新状态。

全部参数及默认值定义在 [`launch/g1/g1_cmd_vel_bridge.launch.py`](launch/g1/g1_cmd_vel_bridge.launch.py)，
可通过同名 launch 参数覆盖，包括 `cmd_vel_topic`、`min_angular_velocity`、`min_in_place_angular_velocity`、
`cmd_vel_timeout_s`、`control_release_timeout_s`、`publish_rate_hz`、
`velocity_ttl_ms`、`socket_timeout_ms`、`connection_file`、`robot_config_path`，例如：

```bash
ros2 launch humanoid g1_cmd_vel_bridge.launch.py cmd_vel_topic:=/navigation/cmd_vel
```

默认读取 `$XDG_STATE_HOME/humanoid-operator/g1/connection.json`，未设置时使用
`$HOME/.local/state/humanoid-operator/g1/connection.json`。如设置了 `G1_CONFIG` 或
自定义 `operator_service.connection_file`，用 `robot_config_path:=/绝对路径/g1.yaml`
或 `connection_file:=/绝对路径/connection.json` 指向相同配置；显式 connection 文件优先。
同机时节点和 `hmi_runtime` 应以同一用户运行，也可用于 `run_g1.sh --real` 启动的服务。

速度桥、`humanoid_common` 及启用 `operator_service.managed_motion` 的 G1 配置须配套升级。
跨机时在导航板单独准备仅当前用户可读的文件，例如 `~/g1_navigation_connection.json`。
从运控板的私有连接文件中只取 `navigation_token`，将地址改成导航板可达的运控板地址。
旧版普通 `token` 无法代替导航凭据。不要复制运控板整份连接文件。

```json
{
  "endpoint": "ws://<运控板IP>:8766",
  "navigation_token": "<运控板生成的导航凭据>"
}
```

```bash
ros2 launch humanoid g1_cmd_vel_bridge.launch.py connection_file:=$HOME/g1_navigation_connection.json
```

## G1 实机：腰部与 IMU 动态 TF

`g1_body_tf_node` 通过 operator WebSocket 接口订阅关节角和基座 IMU，在大脑
计算并发布 TF。小脑只运行 native driver、control 和 `hmi_runtime`，不需要
运行 ROS 2。节点仅订阅测量数据，不申请控制权，不发送控制命令，可与导航速度桥
及其他 operator 客户端共用服务。

### 大小脑跨机部署

小脑保留 `transport.type: shm`，driver、control 和 HMI 仍在本机通信。
让现有的 operator 服务监听大脑可访问的地址，例如在原有实机启动命令中增加：

```bash
run_g1.sh --real --listen 0.0.0.0
```

也可配置小脑 `g1.yaml` 中的 `operator_service.bind_address: "0.0.0.0"`，端口默认
`8766`。已有服务时修改配置后按现有流程重启，无需再启动第二个 HMI 服务。

在大脑准备连接文件，例如 `/home/robot/g1-connection.json`：

```json
{
  "endpoint": "ws://<小脑IP>:8766",
  "token": "<小脑operator服务的有效token>"
}
```

TF 节点沿用 `token` 字段，可填运控板的 `public_token`。仅保存上述两项，文件应只允许运行节点的用户读取。

在大脑加载 ROS 2 和本包环境后启动：

```bash
ros2 launch humanoid g1_body_tf.launch.py \
  connection_file:=/home/robot/g1-connection.json \
  base_height:=0.793
```

节点按远程反馈的 `joint_names` 查找腰部三个关节，无需在大脑安装小脑的机器人
YAML。也可直接运行：

```bash
ros2 run humanoid g1_body_tf_node --ros-args \
  -p connection_file:=/home/robot/g1-connection.json
```

未提供 `connection_file` 时，默认读取 `$XDG_STATE_HOME/humanoid-operator/g1/connection.json`；
未设置 `XDG_STATE_HOME` 时读取 `$HOME/.local/state/humanoid-operator/g1/connection.json`。
文件中的 `endpoint` 仍须指向小脑服务。

TF 使用大脑处理这帧反馈时的本机 ROS 系统时间（`use_sim_time=false`），不将设备
运行时间或小脑接收时间转换为 TF 时间戳。节点信任服务持续提供的有效数据，
不使用 SDK 的 `fresh` / `age_ms` 筛选反馈，避免两板系统时钟偏差导致动态 TF 停发。
只处理 `available` 为真且 `stream_id` / `sequence` 推进的新样本；断线后自动重连并
重新订阅。本机单调时钟超过 `state_timeout_s` 未处理到新的有效样本时告警；
重复、序号倒退、缺少必需关节或 IMU 的反馈不会产生新的动态 TF。
关闭 footprint TF 时只需要腰部关节反馈。

反馈采样率由小脑 `hmi.status_hz` 控制，当前 G1 配置默认 `20 Hz`。
`publish_rate_hz` 是大脑读取最新样本的频率上限，不会重复给旧反馈刷新时间戳；
需要更高测量频率时，可相应提高小脑 `hmi.status_hz`。

### TF 链

默认发布以下链路，不含雷达和四肢 TF：

```text
base_footprint
└── base_link                 # 动态：IMU 去除 yaw 的姿态；高度为配置值
    └── pelvis                # 静态：与 base_link 重合
        └── waist_yaw_link    # 动态：waist_yaw_joint，绕 Z
            └── waist_roll_link   # 动态：waist_roll_joint，绕 X
                └── torso_link    # 动态：waist_pitch_joint，绕 Y
                    └── d435_link     # 静态：模型安装外参，可覆盖
                        └── camera_link   # 静态：单位变换
                            └── 相机 stream / optical / IMU frame（RealSense 驱动发布）
```

节点从远程反馈中按关节名查找腰部角度，使用经过驱动极性、零偏和
机构映射后的反馈，不固定假设数组下标。关节原点与下节静态方案一样，采用
`g1_29dof_rev_1_0.urdf`；腰部链按 yaw → roll → pitch 逐级计算，包含 roll
关节的 `[-0.0039635, 0, 0.044] m` 原点偏移。

先在小脑启动 native driver、control 和 operator 服务，再在大脑启动 TF。
TF 节点本身不启动 driver、control 或 HMI，不申请控制权。

相机驱动的启动方法见下一节。动态方案与 `g1_fact_tf.launch.py` 二选一，且不要
同时运行其他发布同一机体链的 `robot_state_publisher` 或仿真驱动。

### 可测量量与边界

- 当前实机 `whole_body_adapter.cpp` 将 `base_pos` 和基座线速度置零；它们不是
  里程计数据。节点不会用它们发布 `odom -> base_footprint`，也不发布
  `map -> odom`，这两段由外部视觉里程计／定位系统提供。
- `base_quat` 来自 G1 pelvis 上的 HI91 IMU，驱动已完成安装轴变换。节点对
  四元数归一化并去除 yaw，发布 `base_footprint -> base_link` 的身体倾斜。
  footprint 的世界朝向由外部里程计负责；不会把 IMU yaw 再叠加到这条边上。
- `base_height` 仍为配置常量，默认 `0.793 m` 取自模型初始高度。应按站姿实测；
  节点不能测出下蹲、腾空等高度变化。若状态估计器已提供完整基座 TF，使用
  `publish_footprint_tf:=false`，节点只提供 pelvis 与腰部／相机链。
- 节点默认以最多 `50 Hz` 读取最新反馈，仅对合法、未过期且序号推进的测量发布
  动态 TF。反馈中断或超过 `state_timeout_s`（默认 `0.1 s`）后暂停动态 TF，
  反馈恢复后继续，不会持续给旧姿态打新时间戳。
- TF 使用大脑本机 ROS 系统时间，要求 `use_sim_time=false`；这是接收时间近似。
  RealSense 与 TF 节点使用大脑本机系统时钟。

### 参数与检查

launch 支持 `connection_file`、`socket_timeout_ms`、`publish_rate_hz`、`state_timeout_s`、
`base_height`、`publish_footprint_tf`、`footprint_frame`、`base_frame`、`camera_frame`
以及 `camera_x/y/z`、`camera_roll/pitch/yaw`。坐标系名称应互不相同；`base_frame`
默认 `base_link`，节点另行发布它与模型 `pelvis` 的单位变换。

```bash
ros2 launch humanoid g1_body_tf.launch.py --show-args
ros2 run tf2_ros tf2_echo pelvis torso_link
ros2 run tf2_ros tf2_echo base_footprint camera_link
```

## G1 实机：D435i 静态 TF（固定姿态）

`g1_fact_tf.launch.py` 参考 `linglong_fact_tf.launch.py`，仅发布 G1 机体到
D435i 的安装链，不包含雷达。采用
`application/native/humanoid_unitree_g1/resources/urdf/g1_29dof_rev_1_0.urdf`
的关节原点和相机安装参数：

```text
base_footprint
└── base_link                  # 与 pelvis 重合，默认距地面 0.793 m
    └── pelvis
        └── waist_yaw_link
            └── waist_roll_link
                └── torso_link
                    └── d435_link
                        └── camera_link
                            └── 相机各 stream / optical / IMU frame（RealSense 驱动发布）
```

这里的机体和腰部 TF 是**固定姿态近似**，适用于腰部固定、机体近似保持该姿态的
场景；不会读取实机关节反馈。`base_height=0.793` 来自 MJCF 中 pelvis 的初始
高度，并非实机站姿标定值。应按当前站姿测量 pelvis 离地高度；机体倾斜、下蹲和
腰部运动时应改用状态估计及动态关节 TF。该 launch 不发布 `map -> odom` 或
`odom -> base_footprint`，这两段由定位和里程计节点提供。

编译并加载本包后，在两个终端分别启动 TF 和 RealSense 驱动：

```bash
ros2 launch humanoid g1_fact_tf.launch.py base_height:=0.793

# 需安装 realsense2_camera；camera_name=camera 对应 camera_link。
# camera_namespace 只影响话题命名；以下话题位于 /camera/camera/ 下。
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=camera publish_tf:=true \
  enable_color:=true enable_depth:=true align_depth.enable:=true \
  enable_gyro:=true enable_accel:=true
```

`torso_link -> d435_link` 默认 `xyz=[0.0576235, 0.01753, 0.42987] m`，
`rpy=[0, 0.8307767239493009, 0] rad`，即约向下俯视 47.6°。这取自模型中的
`d435_joint`，用于 D435i 的安装参考；实际安装与模型有差异时，用 `camera_x/y/z`
和 `camera_roll/pitch/yaw` 覆盖标定外参。旧版非 `rev_1_0` 模型的腰部和相机
偏移不同，不能只替换相机高度就混用整条链。

`d435_link -> camera_link` 为单位变换。RealSense 驱动负责从 `camera_link`
到彩色、深度、光学和 D435i 内置 IMU 的标定 TF；不要再手工添加一套 optical
旋转或把相机 IMU 当作 pelvis IMU。若驱动的实际根 frame 不同，通过
`camera_frame:=实际根frame` 对齐。

已有状态估计器时，设置 `publish_footprint_tf:=false`；已有
`robot_state_publisher` 发布 pelvis 到 torso 的动态关节链时，设置
`publish_body_tf:=false`，并由现有系统连接 `base_link` 与 `pelvis`。如果它也
发布模型中的 `d435_joint`，同时设置 `publish_camera_mount_tf:=false`，避免
重复 TF。无雷达的机器人描述也应删除原始 URDF 中的 `mid360_joint/link`。

检查 TF 和参数：

```bash
ros2 launch humanoid g1_fact_tf.launch.py --show-args
ros2 run tf2_ros tf2_echo base_footprint camera_link
ros2 run tf2_ros tf2_echo camera_link camera_color_optical_frame
```

默认零腰角下，`base_footprint -> camera_link` 的位置为
`[0.05366, 0.01753, 1.26687] m`，俯仰为 `0.8307767239493009 rad`。

## RGBD 建图与 Nav2 导航

### 依赖与输入

除前述 native underlay 与本包外，运行环境还需 `rtabmap_slam`、`rtabmap_util`、
`imu_complementary_filter`、`nav2_bringup`、`nav2_theta_star_planner`、
`nav2_velocity_smoother` 和 `nav2_regulated_pure_pursuit_controller`。
启用可视化时还需 `rtabmap_viz`。完整运行依赖见 [`package.xml`](package.xml)。

启动前需由上游提供以下话题和 TF；实机默认使用系统时间 `use_sim_time:=false`：

| 输入 | 要求 |
| --- | --- |
| `/camera/color/image_raw` | `sensor_msgs/msg/Image`，彩色图像 |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image`，与彩色图像对齐的深度图 |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo`，对应彩色图像的内参 |
| `/camera/aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo`，深度点云转换使用的对齐内参 |
| `/camera/imu` | `sensor_msgs/msg/Imu`，原始加速度和角速度；`use_imu:=true` 时使用 |
| `/odom` | `nav_msgs/msg/Odometry`，连续的平面里程计 |
| `odom -> base_footprint` | 外部里程计提供的动态 TF |
| `base_footprint -> 相机 optical frame` | 本文机体／安装 TF 与相机驱动 TF 组成的完整链 |

当前 `g1_rgbd_slam.launch.py` 固定使用这些话题名，且 RTAB-Map 设置
`approx_sync=false`，要求输入 RGB、深度和 CameraInfo 时间戳匹配。RealSense
驱动原始话题通常与这里不同；使用上一节的驱动命令时，应在上游将以下话题重映射或转发：

| RealSense 话题（上一节默认命名） | 本方案输入 |
| --- | --- |
| `/camera/camera/color/image_raw` | `/camera/color/image_raw` |
| `/camera/camera/aligned_depth_to_color/image_raw` | `/camera/aligned_depth_to_color/image_raw` |
| `/camera/camera/color/camera_info` | `/camera/color/camera_info` |
| `/camera/camera/aligned_depth_to_color/camera_info` | `/camera/aligned_depth_to_color/camera_info` |
| `/camera/camera/imu` | `/camera/imu` |

必须使用对齐到彩色的深度图和对应内参；仅修改话题名不能完成图像对齐或时间同步。
当前 launch 可通过 `imu_raw_topic` 和 `imu_filtered_topic` 修改 IMU 话题；
图像话题名和同步方式需调整
[`g1_rgbd_slam.launch.py`](launch/g1/g1_rgbd_slam.launch.py) 中的 remappings 与 parameters。

默认 `use_imu:=true`，启动互补滤波器，将 `/camera/imu` 的原始加速度和角速度
转换为 `/camera/imu_filtered` 上的姿态，再交给 RTAB-Map。滤波器不使用磁力计，
开启自适应加速度增益和静稳零偏估计，输入 QoS 为 Best effort；它不发布 TF。
IMU 消息保留原始 frame，仍需提供该 frame 到 `base_footprint` 的 TF。
设置 `use_imu:=false` 会同时关闭滤波器、隔离 RTAB-Map 的 IMU 输入并禁用重力约束。

实机 `g1_body_tf_node` 只提供身体倾斜和腰部／相机链，**不提供 `/odom` 或
`odom -> base_footprint`**。本节 launch 也不启动 `rgbd_odometry`；需先接入并验证
外部视觉里程计或状态估计器。RTAB-Map 发布 `map -> odom`，不要同时让其他定位节点
发布这条 TF。使用 MuJoCo RGBD DRIVER 时，里程计和机体／相机 TF 已由仿真提供，
不要再启动实机 TF launch。

### 分步启动

以下命令在 `spacemit_robot` 根目录执行，各终端均需先加载
`output/staging/setup.bash`。实机先启动 native 运控、相机、机体 TF 和外部里程计，
确认上表输入就绪后，再分别启动：

```bash
# 终端 1：建图、点云和障碍物分割；按需启用 RTAB-Map 可视化
ros2 launch humanoid g1_rgbd_slam.launch.py start_viz:=true \
  database_path:=$HOME/.ros/g1_real_map.db

# 终端 2：导航（不启动建图、定位、相机或速度桥）
ros2 launch humanoid g1_rgbd_nav2.launch.py

# 终端 3：速度桥；若前面的流程已启动该节点，不要重复启动
ros2 launch humanoid g1_cmd_vel_bridge.launch.py
```

用 TUI 选择经验证的行走策略并手动进入 `RL`，按 `U` 释放控制权后，再通过 RViz
的 `Nav2 Goal` 或 `NavigateToPose` action 发送目标。导航节点不会自动选择策略或
切换 FSM。切回 TUI 前先取消导航目标并停止其他速度发布者，等待桥接释放控制权后按 `L`。

启动后的数据链为：

```text
RGBD + /odom + TF -> RTAB-Map -> /map、map -> odom
/camera/imu -> 互补滤波 -> /camera/imu_filtered -> RTAB-Map 重力约束
深度图 -> /camera/cloud -> /camera/ground、/camera/obstacles -> Nav2 costmap
Nav2 -> velocity_smoother -> /cmd_vel -> g1_cmd_vel_bridge -> native operator 服务
```

这套配置使用深度点云，无需 `/scan`。SLAM launch 始终启动点云与分割节点，
`start_viz` 仅控制 `rtabmap_viz`，不启动 RViz。Nav2 launch 引入
`nav2_bringup/navigation_launch.py`，不启动 AMCL 或 map server。

启动时 `g1_nav2_startup.py` 最多等待 120 秒让地图和里程计 TF 就绪，然后读取
生命周期管理器的节点列表，确认所有 `get_state` 服务均有响应且节点均未配置，
再向 `/lifecycle_manager_navigation/manage_nodes` 请求启动。若管理器明确返回失败，
仅在全部未配置或仅首个控制器处于 inactive 时允许重试一次。后者会先清理尚未激活的
控制器。若启动结果未知、已有节点激活或重试失败，停止自动处理并记录错误。
该脚本在启动结束后退出，不在导航过程中重启节点。

### 参数、地图与定位

| launch | 参数与默认值 |
| --- | --- |
| `g1_rgbd_slam.launch.py` | `use_sim_time:=false`、`localization:=false`、`odom_tf_linear_variance:=0.0001`、`odom_tf_angular_variance:=0.0001`、`use_imu:=true`、`imu_raw_topic:=/camera/imu`、`imu_filtered_topic:=/camera/imu_filtered`、`imu_gain_acc:=0.01`、`imu_gravity_sigma:=0.3`、`start_viz:=false`、`database_path:=$HOME/.ros/g1_rgbd_map.db` |
| `g1_rgbd_nav2.launch.py` | `use_sim_time:=false`、`mapping:=false`、`controller:=rpp`，显式传入 `params` 时优先使用指定的完整 YAML |

当前 `odom_frame_id=odom`，RTAB-Map 从 TF 获取里程计，不读取 `/odom` 消息中的协方差。
`odom_tf_linear_variance` 的单位为 m²，`odom_tf_angular_variance` 的单位为 rad²；
方差越小，图优化越信任外部里程计。默认均为 `0.0001`，相对 RTAB-Map 默认
`0.001` 将里程计约束权重提高约 10 倍。SLAM 和定位模式均显式设置
`Optimizer/VarianceIgnored=false`，保留方差权重。回环检测与拒绝阈值保持原值，
便于单独评估里程计权重的影响。

数据库默认路径在启动时展开为当前用户的绝对路径。SLAM 模式启动时会清空
`database_path` 指定的数据库并重新建图；定位模式保留并加载已有数据库。
实机和仿真应分别保存。正常退出建图后，用同一数据库
进入定位模式，再单独启动上述 Nav2 与速度桥：

```bash
ros2 launch humanoid g1_rgbd_slam.launch.py localization:=true \
  database_path:=$HOME/.ros/g1_real_map.db
```

定位模式设置 `Mem/IncrementalMemory=false`、`Mem/InitWMWithAllNodes=true`。
仅此模式启动 `g1_localization_node`，自动切换 RTAB-Map 的视觉配准算法。
启动时用 SIFT 重新提取候选位置的特征（`Vis/FeatureType=1`、
`SIFT/ContrastThreshold=0.006`、`RGBD/LoopClosureReextractFeatures=true`）。
收到有效的 `/info` 匹配事件或 map 系下低方差的 `/localization_pose` 后，
在线恢复 GFTT + ORB（对应参数为 `8`、`0.04`、`false`），不重启 RTAB-Map。
只出现候选约束、栅格或 TF 时继续等待。手动发布 `/initialpose` 或连续 30 秒无有效
匹配时重新启用 SIFT。该过程保留视觉词典和匹配门槛，建图模式沿用原参数。
可用 `ros2 topic echo /g1/localization/status` 查看切换状态。节点通过
`/rtabmap/set_parameters_atomically` 一次提交三项字符串参数，调用
`/rtabmap/update_parameters` 刷新 RTAB-Map，回读一致后才报告
`sift` 或 `orb`。读写失败时记录警告并自动重试。

也可将当前 `/map` 导出为二维栅格，但栅格文件不能替代 RTAB-Map 的视觉定位数据库：

```bash
ros2 run nav2_map_server map_saver_cli -f "$HOME/g1_map" \
  --ros-args -p use_sim_time:=false
```

仿真中使用本包的 SLAM／Nav2 launch 时，两者均传 `use_sim_time:=true`，并确保
仿真发布 `/clock`。Nav2 launch 会用该参数覆盖 YAML 中的 `use_sim_time`。
完整仿真也可直接按 `humanoid_mujoco` 的 README 启动，避免重复启动同一组节点。

### 选择 G1 导航控制器

两种配置共用 Theta* 全局规划器。启动时选择一套，切换前先结束任务并停止导航。
使用 [Web 控制台](web/g1/README.md) 时，直接在「导航控制器」中选择，无需重复运行下列命令。

| 参数 | 路径跟踪和速度平滑 | 到达容差（位置、朝向） |
| --- | --- | --- |
| [`controller:=rpp`](config/g1/g1_rgbd_nav2_params.yaml)（默认） | Regulated Pure Pursuit，巡航 0.50 m/s，横向速度为零 | 0.20 m、1.50 rad |
| [`controller:=omni`](config/g1/g1_rgbd_nav2_omni.yaml) | G1 全向，巡航 0.45 m/s，横移上限 0.22 m/s，转向上限 0.65 rad/s | 0.20 m、1.50 rad |

```bash
ros2 launch humanoid g1_rgbd_nav2.launch.py controller:=omni
# 另一个已加载相同 ROS 环境的终端
ros2 param get /controller_server FollowPath.plugin
```

全向配置应返回 `humanoid::G1OmniController`。本包独立编译和注册该插件，算法移植自
`humanoid_mujoco` 的 G1 全向控制器（`9053f18`），实机不需要加载仿真包。边建图边导航时
在任一配置上追加 `mapping:=true`，将规划限制在已知区域。

全向控制器沿路径切线调整朝向，用横移修正侧向偏差。目标在 1.5 m 以内、路径近似直达且目标
朝向接近当前朝向时，优先保持朝向平移。横移时允许最多 0.08 m/s 的负向纵向速度补偿前漂。
控制器按 1 秒预测窗口检查局部代价地图中的机身足迹，遇到阻挡、未知栅格或越界会报告失败。
先确认所选 RL 步态支持横移，并留意前置相机的侧方盲区。调整 `FollowPath` 速度时同步核对
`velocity_smoother` 的三轴限速与加减速设置。

### 代价地图

局部和全局代价地图都使用二维 `ObstacleLayer`。两者用 `/camera/obstacles` 标记和清除障碍，
用 `/camera/ground` 仅做射线清除。射线按 XY 平面投影，地面重新可见后可清除同一平面位置
不同高度的旧标记。全局地图保留 `StaticLayer`，静态地图中的障碍不会随地面射线清除。
局部和全局分别按 5 Hz、2 Hz 更新和发布，局部不再发布 `/local_costmap/voxel_grid`。

清除依赖射线覆盖，视野外的旧标记仍可能保留。二维投影也可能越过近处的低矮物体，
相机近距离盲区不能仅凭代价地图判断安全。首次使用时保持机器人静止，用可见障碍物验证
放入、保留和移走时的两张代价地图，再进行行走测试。

若使用限速更低的自定义机器人配置，需同步下调 Nav2 限速。更换策略或平台后，仍需验证
速度范围、机体 footprint、障碍物高度与目标容差。可按以下方式加载自定义配置或查看参数。

```bash
ros2 launch humanoid g1_rgbd_nav2.launch.py params:=/绝对路径/g1_nav2.yaml
ros2 launch humanoid g1_rgbd_slam.launch.py --show-args
ros2 launch humanoid g1_rgbd_nav2.launch.py --show-args
```

## 常见问题

- 桥接状态显示 `online=false` 或连接失败：确认 driver、`control_runtime` 和
  `hmi_runtime` 已启动，且使用同一机器人配置和 operator connection 文件。
- 收到 `/cmd_vel` 但机器人不动：确认反馈在线、HMI 已连接、状态为 `RL` 且无故障，
  未启用轨迹播放，并确认其他客户端未持有控制权。节点不会自动选择策略或切换 FSM；从 TUI 交接时
  先按 `U`，进入 RL 后重新发布速度。
- TUI 暂时无法接管时检查速度桥的 `owner`、`blocked` 和 `forwarding`。先取消目标并让发布者发零后停止，
  等待释放后按 `L` 接管。仅断流且语音离线时默认有 5 秒宽限期。
- 相机 TF 不连通：确认 RealSense 的实际根 frame 与 `camera_frame` 一致，且驱动
  启用了 `publish_tf`。本 launch 不提供定位和里程计 TF。
- RTAB-Map 没有地图或提示等待数据：检查 RGB、对齐深度、CameraInfo 的话题名与
  时间戳，以及 `/odom`、`odom -> base_footprint` 和相机 TF 是否就绪；实机不要
  启用 `use_sim_time`。默认使用精确同步，仅有话题但时间戳不匹配也无法建图。
- Nav2 未输出速度或停滞：先检查 `/map`、定位 TF、`/camera/obstacles` 和导航节点
  lifecycle 状态，再检查 `/cmd_vel` 与 `/g1_cmd_vel_bridge/status`。地图和路径正常
  但机器人不动时，还需核对策略速度阈值及控制权；Nav2 不负责进入 RL。
- 找不到 `robot_base` 或 `transport_executor`：先执行 `m -C` 构建 native underlay。

## 版本与发布

当前包版本和依赖信息以 `package.xml` 为准，主要兼容 ROS2 Humble。

## 贡献方式

请从最新主分支创建功能或修复分支，确保构建、单元测试和 lint 检查通过后提交
Pull Request。贡献者与维护者名单见：`CONTRIBUTORS.md`。

## License

本组件源码文件头声明为 Apache-2.0，最终以本目录 `LICENSE` 文件为准。
