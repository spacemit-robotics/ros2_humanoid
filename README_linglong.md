# LingLong 人形机器人 ROS2 控制

## 项目简介

`humanoid` 将 ROS2 导航、终端控制和 TF 接入 LingLong 的 native 运控链路。
G1 的速度桥接与 D435i TF 说明见 [README_g1.md](README_g1.md)。

- `humanoid_nav_rl_bridge_node`：通过 `hmi_runtime` 的 operator socket 服务将 Nav2
  `/cmd_vel` 接入 RL 运控链路，用于 MuJoCo 仿真和实机导航。
- `humanoid_cmd_vel_hmi_node`：通过同一 operator socket 服务接收 ROS2 `/cmd_vel`，
  并保留已有 ZMQ 语音动作兼容入口。
- `humanoid_head_tf_node`：只读获取 LingLong 头部 yaw、pitch 实机关节角度，发布
  头部动态 TF；配套 launch 通过 `tf2_ros` 发布相机静态 TF，无需 URDF，
  用于实机建图避障场景。

控制节点使用公开的 `operator_client` 接口，不再直接充当 transport HMI 写端；
`humanoid_head_tf_node` 只读观察 SHM 状态。不修改 `control_runtime`、
`driver_runtime` 或策略实现。

## 功能特性

- 将 ROS2 `Twist` 转换为纵向、横向和转向速度指令。
- 支持自动选择 RL 策略并请求 FSM 进入 RL 状态。
- 支持速度限幅、加速度限制、指令超时清零和 RL 状态门控。
- 通过状态话题观察控制连接、FSM、策略和速度门控状态。
- 提供 LingLong 导航专用 launch、参数和头部／相机 TF。
- 本包不提供底层 driver、`control_runtime`、RL 策略模型或 Nav2。

## 快速开始

以下流程在 `spacemit_robot` 根目录执行。

### 环境准备

准备 ROS2 Humble，并先构建 `application/native/humanoid_common`，确保
`robot_base`、`transport_executor` 和 `operator_client` 已安装到 `output/staging`。

### 构建编译

```bash
source build/envsetup.sh
lunch k3-com260-kit-humanoid-linglong
m -C
m -R
```

`m -C` 构建 native underlay，`m -R` 构建包括 `humanoid` 在内的 ROS2 包。

### 运行示例

仿真时先用一键脚本启动 MuJoCo driver、`control_runtime` 和无界面
`hmi_runtime`，再启动桥接节点。`--no-tui` 避免终端 TUI 与 ROS 节点竞争控制权：

```bash
source /opt/ros/humble/setup.bash
# 终端 1
source output/staging/setup.bash
run_linglong.sh --sim --no-tui
```

```bash
# 终端 2
source output/staging/setup.bash
ros2 launch humanoid linglong_nav_rl_bridge.launch.py \
  robot_config_path:=$PWD/application/native/humanoid_linglong/config/linglong.yaml \
  auto_fsm:=true \
  auto_policy:=walk_mjlab
```

若已分别启动 `run_driver_linglong.sh --sim` 和 `run_control_linglong.sh`，则只需再运行
`run_hmi_linglong.sh --sim`。`run_hmi_linglong.sh` 本身仅启动 operator 服务，不负责
创建 MuJoCo 窗口；窗口由 MuJoCo driver 创建。

`auto_fsm:=true` 会自动请求执行
`POWER_OFF -> DAMP -> HOME -> ZERO -> RL`。可通过以下命令检查状态：

```bash
ros2 topic echo /humanoid_nav_rl_bridge/status
```

## 详细使用

数据流如下：

```text
Nav2 /cmd_vel
  -> humanoid_nav_rl_bridge
  -> operator_client (WebSocket)
  -> hmi_runtime / operator_service
  -> transport HMI command
  -> control_runtime / behavior_manager
  -> RL locomotion policy
  -> DRIVER transport endpoint
```

节点仅在控制端在线、FSM 处于 `RL` 且当前策略与 `auto_policy` 匹配时转发速度。
参数默认值见 [`config/linglong/linglong_nav_rl_bridge.yaml`](config/linglong/linglong_nav_rl_bridge.yaml)。
后续完整接口和部署方式以 SpacemiT Robot 官方文档为准。

## ROS2 cmd_vel operator 客户端

`humanoid_cmd_vel_hmi_node` 是 `hmi_runtime` 的无界面 ROS2 客户端。它订阅
`/cmd_vel`，通过安装的 `liboperator_client.so` 申请并续租控制权，再由
`operator_service` 完成状态校验、速度限幅和 transport 转发。终端操作界面已独立为
`hmi_tui`；需要时可另开终端运行 `run_hmi_tui_linglong.sh`，但同一时刻只能有一个
客户端持有控制权。没有控制权时只能查询状态，节点退出只释放自己的控制权。

通过 ZMQ `walk`、`stand`／`stop` 显式选择行走或站立模式；全身配置中的
`stand` 选择 `stand_mjlab/RL`，静态配置中的 `stand` 进入 `TRAJECTORY`；
ROS `/cmd_vel` 和 ZMQ 速度命令仅在 `walk_mjlab` 已进入 `RL` 后生效。
零速度及速度命令超时只清零速度，保持当前行走策略。由于底层只允许在 `POWER_OFF`
或 `DAMP` 切换策略，节点会先清零速度，等待 `DAMP`，切换模型并等待 Control
回传，然后按 `HOME → ZERO → RL` 恢复。任何故障、状态断线或请求超时都会
中止自动恢复。单次 ZMQ 速度命令默认
有效 10 秒，ROS `/cmd_vel` 默认超时 0.5 秒，超时后立即清零速度。
切换期间的速度命令不会缓存；策略就绪后需要发送新的速度命令。

启动 driver、control 和 `run_hmi_linglong.sh` 后运行该节点；ROS 节点会读取
`hmi_runtime` 创建的 connection 文件：

```bash
source output/staging/setup.zsh
ros2 run humanoid humanoid_cmd_vel_hmi_node \
  "$PWD/application/native/humanoid_linglong/config/linglong.yaml"
```

可选 ROS2 参数：

```bash
ros2 run humanoid humanoid_cmd_vel_hmi_node \
  "$PWD/application/native/humanoid_linglong/config/linglong.yaml" \
  --ros-args \
  -p cmd_vel_topic:=/cmd_vel \
  -p cmd_vel_timeout_s:=0.5 \
  -p cmd_vel_bias_x:=0.0 \
  -p cmd_vel_bias_y:=0.2 \
  -p cmd_vel_bias_yaw:=0.0 \
  -p connection_file:="" \
  -p zmq_endpoint:=tcp://127.0.0.1:5565
```

`connection_file` 为空时，节点按 YAML 的 `operator_service.connection_file`，或
`$XDG_STATE_HOME/humanoid-operator/<robot>/connection.json`（未设置时使用
`$HOME/.local/state/...`）自动定位。ROS 节点和 `hmi_runtime` 必须以同一普通用户运行。

三个速度偏置参数默认均为 `0.0`。收到的 x、y、yaw 只要有一个非零，
就分别给三个分量加上对应偏置，再按当前策略的速度范围限幅；三个分量全为零时不加偏置。
行走策略正在 RL 运行时，收到全零速度或速度命令超时会下发零速度，
不会请求站立策略。需要站立时发送 ZMQ `stand` 或 `stop`。

### ZMQ 命令入口

节点在 `zmq_endpoint` 上提供 JSON 请求／应答接口，默认仅监听本机。客户端
使用 ZeroMQ `REQ` 连接，节点使用 `REP` 应答。应答中的 `ok` 表示请求已接收，
`status` 可查询 Control 回传的实际状态；策略切换和交互动作可能仍在执行中。
ZMQ 速度请求在 `duration_s` 指定的时间内优先于 ROS `/cmd_vel`，到期后恢复接收 ROS 速度。

| 请求 | 效果 |
| --- | --- |
| `{"op":"status"}` | 查询在线状态、FSM、当前及目标策略、故障、交互阶段 |
| `{"op":"walk"}` | 清零速度并请求行走策略；等待状态变为 `RL`、`walk_mjlab` 后再发送速度 |
| `{"op":"stand"}` 或 `{"op":"stop"}` | 清零速度并请求站立策略 |
| `{"op":"forward","vx":0.2}` | 在就绪的行走策略下请求前进 |
| `{"op":"velocity","vx":0.2,"vy":0,"wz":0,"duration_s":10}` | 在就绪的行走策略下请求速度；`duration_s` 范围 0.1～30 秒 |
| `{"op":"wave"}` | 在就绪的站立策略下请求 `wave_hello` 交互动作 |
| `{"op":"interaction","action":"heart_both"}` | 在就绪的站立策略下请求已注册交互动作 |
| `{"op":"cancel"}` | 取消当前交互动作 |

示例（需安装 `python3-zmq`）：

```python
import json
import zmq

socket = zmq.Context.instance().socket(zmq.REQ)
socket.connect("tcp://127.0.0.1:5565")
socket.send_json({"op": "walk"})
print(socket.recv_json())
# 查询 status，待 mode=RL、policy=walk_mjlab 且 switching=false 后：
socket.send_json({"op": "forward", "vx": 0.2, "duration_s": 10})
print(socket.recv_json())
```

站立策略的语音动作控制脚本见 [`scripts/linglong/asr_action_control.py`](scripts/linglong/asr_action_control.py)，
启动方法和文本试运行方式见 [LingLong 脚本说明](scripts/linglong/README.md)，
录音依赖与共享 ASR 后端配置见 [通用脚本说明](scripts/common/README.md)。

不要同时启动该节点和 `run_hmi_linglong.sh`，因为二者都是 HMI transport 端。

## LingLong 头部与相机 TF

`humanoid_head_tf_node` 以只读方式旁路观察 LingLong SHM 状态，不会消费
`control_runtime` 的状态数据，也不会发送控制命令。节点根据实机反馈的
`head_yaw_joint` 和 `head_pitch_joint` 发布头部动态 TF；配套 launch 使用
`tf2_ros/static_transform_publisher` 发布相机静态 TF：

```text
base_link -> head_yaw_link -> head_pitch_link -> camera_link
```

`base_link` 是该节点创建的 TF 根坐标系，不发布 `world` 或 `odom` 到
`base_link` 的变换。头部坐标关系为：

- `base_link -> head_yaw_link`：平移为 `[0, 0, 0.4168]` 米，旋转为
  `Rz(head_yaw_joint)`。即 yaw 关节绕位于 `base_link` 上方 0.4168 米处的 Z 轴
  旋转；yaw 为零时两坐标系方向一致。
- `head_yaw_link -> head_pitch_link`：平移为 `[0, 0, 0]`，旋转为
  `Ry(head_pitch_joint)`。pitch 为零时两个坐标系的原点和方向完全重合；pitch
  改变后原点仍重合，仅 `head_pitch_link` 绕共同原点的 Y 轴旋转。

旋转正方向遵循右手定则，关节角使用经过硬件极性和零偏标定后的弧度值。节点收到
有效实机关节反馈前不会发布上述动态 TF。`head_mount_xyz` 可覆盖默认的
`[0, 0, 0.4168]`。

相机外参是 `head_pitch_link -> camera_link` 静态 TF，因此相机会同时跟随头部
yaw 和 pitch 运动。默认值为平移
`[0.035, 0.039, 0.24]` 米和 RPY `[0.0, 0.523, 0.0]` 弧度。启动完整 TF：

```bash
source output/staging/setup.zsh
ros2 launch humanoid linglong_head_tf.launch.py \
  robot_config_path:=$PWD/application/native/humanoid_linglong/config/linglong.yaml
```

可通过 launch 参数覆盖相机静态外参和坐标系名称：

```bash
ros2 launch humanoid linglong_head_tf.launch.py \
  robot_config_path:=$PWD/application/native/humanoid_linglong/config/linglong.yaml \
  camera_x:=0.035 camera_y:=0.039 camera_z:=0.24 \
  camera_roll:=0.0 camera_pitch:=0.523 camera_yaw:=0.0 \
  camera_parent_frame:=head_pitch_link camera_frame:=camera_link
```

launch 内部按 ROS2 Humble 的位置参数顺序 `x y z yaw pitch roll parent child`
启动 `static_transform_publisher`。这里的 `camera_roll`、`camera_pitch` 和
`camera_yaw` 仍分别表示绕 X、Y、Z 轴的旋转。

动态 TF 节点还支持 `base_frame`、`yaw_frame`、`pitch_frame`、
`head_mount_xyz`、`publish_rate_hz` 和 `state_timeout_s` 参数。该节点仅支持
`transport.type: shm`，应与 driver、control 运行在同一台机器并具有状态共享内存
的读取权限。

启动后可分别检查动态头部 TF 和相机静态 TF：

```bash
ros2 run tf2_ros tf2_echo base_link head_yaw_link
ros2 run tf2_ros tf2_echo head_yaw_link head_pitch_link
ros2 run tf2_ros tf2_echo head_pitch_link camera_link
```

## 常见问题

- 状态显示 `control=offline`：确认 driver 和 `control_runtime` 已启动，并使用同一
  `robot_config_path`。
- 无法自动进入 RL：确认 `auto_fsm:=true`、策略模型存在且 `auto_policy` 名称有效。
- 收到 `/cmd_vel` 但机器人不动：确认状态为 `mode=RL`、策略匹配且
  `velocity_gate=open`。
- 启动 MuJoCo 一体化方案时发生 DRIVER 冲突：不要同时启动原生
  `driver_runtime`。
- 找不到 `robot_base` 或 `transport_executor`：先执行 `m -C` 构建 native
  underlay。

## 版本与发布

当前包版本和依赖信息以 `package.xml` 为准，主要兼容 ROS2 Humble。当前提供的
LingLong 参数和启动接口在正式发布前可能调整。

## 贡献方式

请从最新主分支创建功能或修复分支，确保构建、单元测试和 lint 检查通过后提交
Pull Request。贡献者与维护者名单见：`CONTRIBUTORS.md`。

## License

本组件源码文件头声明为 Apache-2.0，最终以本目录 `LICENSE` 文件为准。
