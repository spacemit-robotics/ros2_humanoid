# G1 导航控制台

本机运行 C++17 ROS 2 节点和 HTTP 服务。浏览器只加载随包安装的 HTML、CSS 和 JavaScript，无需 Node.js、CDN、rosbridge 或 RViz。两种导航模式和地图管理均在「导航」页左侧。独立的「建图」页保留为空。

## 安装和自启动

在 G1 大脑上以 `bianbu` 运行。沿用 [G1 导航环境](../../slam_nav2_g1.md)，需要 ROS 2 Humble、Nav2、RTAB-Map、map_msgs、Boost.Beast、libpng、SQLite3、zlib 和 nlohmann-json。

```bash
cd ~/spacemit_robot
source build/envsetup.sh
lunch k3-com260-kit-humanoid-unitree-g1
m -R
./application/ros2/humanoid/web/g1/install.sh
systemctl --user status g1-web.service
```

安装脚本会配置两个 systemd 用户单元，启用 linger 和 Web 开机自启。升级前先结束本服务的导航任务并停止托管的导航服务，再重复构建和安装。脚本不会启动建图，也不会修改相机服务、速度桥连接文件或默认数据库。

同一局域网访问 `http://<大脑IP>:38761/`。默认监听所有 IPv4 网卡，包括非局域网接口。任何能访问该端口的设备都可以直接控制导航、管理地图、查看和清理日志，无需登录。HTTP 不加密，请仅在可信网络中使用，并限制不可信网段访问。

改端口时运行 `systemctl --user edit g1-web.service`，在 `[Service]` 中将 `Environment=G1_WEB_PORT=38761` 改为所需端口。停止导航后运行 `systemctl --user restart g1-web.service`。

## 操作

1. 确认相机、MID360、FAST-LIO、速度桥连接文件和现场条件满足原有导航要求。里程计初始化时保持机器人静止。Web 与导航单元使用 `ROS_DOMAIN_ID=73` 和源码目录的 `config/g1/g1_fastdds.xml`。
2. 在左侧选择「加载已有地图」或「边建图边导航」，再点击「启动导航服务」。切换模式前必须停止导航。托管单元同时管理速度桥（交权超时 20 秒）、固定 TF、里程计、RTAB-Map 和 Nav2。优先使用 `~/start_odom.sh`，缺失时使用包内安装的脚本。启动失败后查看日志，不自动重启运动链路。仅 Web 随开机启动。
3. 若已在终端分步启动导航，Web 会接入同一 ROS 域。不要重复启动。外部启动时屏幕以实时 `/map` 为准，数据库选择只影响下次托管启动。外部节点由原启动端停止。
4. 加载已有地图时，在「地图管理」选用数据库。启动参数为 `localization:=true`，等待 RTAB-Map 自动匹配。手动纠偏时点「初始定位」，在地图按下指定位置，朝期望方向拖动。也可以输入 map 系下的 X、Y（米）和朝向（度，逆时针为正）。确认后发布 `/initialpose`，等待新匹配。栅格可见本身不代表定位有效。新建图时参考下节。
5. 确认机身位置、方向正确并按原流程手动进入可导航的 RL 状态，再选「设置目标」。确认后通过 `/navigate_to_pose` 提交，页面显示目标、规划路径、剩余距离、耗时和恢复次数。服务不切换运动模式，不直接发送速度。只允许在已知空闲栅格内选点，通行性和避障仍由 Nav2 判断。
6. 「取消导航」只取消此 Web 发起的目标。浏览器关闭或断网不会自动取消已送达的目标。取消请求需要 Nav2 确认，不能代替硬件急停。请在现场保留独立急停措施，核对机器人已停稳后再停服务。

滚轮或双指缩放，拖动平移。选点时可按 Shift 拖动平移。适配全图和跟随机器人按钮位于右下。坐标轴红色为 +X，绿色为 +Y。绿色框优先使用 Nav2 实时 footprint，缺失时按 G1 参数的 0.30 m × 0.50 m 矩形绘制。

## 边建图边导航

1. 无需预先选择地图。启动时使用 `ros2 launch humanoid g1_rgbd_slam.launch.py database_path:=<新库路径>` 的默认建图模式。该模式会清空指定路径，Web 为每次启动单独生成 `~/.ros/g1_web/maps/slam_日期_时间.db`，启动脚本遇到已有文件会退出。
2. 等待实时栅格、TF 和 RTAB-Map 数据就绪。新地图无需先匹配旧地图。导航门限仍然生效，只能向已知空闲区域发送目标。此模式单独传递 `mapping:=true` 给 Nav2，将全局规划器的 `allow_unknown` 置为 `false`，避免路径穿越未知栅格。加载已有地图时沿用原规划器参数。
3. 结束或取消当前任务，确认机器人已停稳，再点「保存地图」并输入新名称。Web 调用 `/rtabmap/backup`，校验数据库并写入当前二维栅格。保存过程中建图会短暂停顿。保存后继续建图，可用不同名称多次保存。快照和工作库各自占用磁盘空间。
4. 正常停止后工作库保留在地图列表。要用某份快照导航，在「地图管理」中选用它，切回「加载已有地图」再启动。保存快照不会切换当前地图。

## 数据与传输

| 数据 | 来源与处理 |
| --- | --- |
| 实时栅格 | `/map`，使用 transient local，处理原点平移、旋转及栅格纵轴方向 |
| 代价与膨胀 | `/global_costmap/costmap` 和 `/local_costmap/costmap` 以及各自的 `_updates`，显示 Nav2 合成结果的非零代价，紫色为全局，橙色为局部。颜色包含致命障碍及膨胀代价，无法从合成结果单独分离插件原始输出 |
| 点云 | `/camera/obstacles` 按采集时间变换到 odom，保留高度 0.12–2 m 范围，4 cm 平面去重，每次最多 1200 点，每点两个小端 int16，最大 4800 字节。超过 1.5 秒清除 |
| 坐标和机器人 | TF 的 map、odom、base_footprint，`/local_costmap/published_footprint`，路径取自 `/plan` |
| 定位状态 | 需要新鲜 TF、实时地图、3 秒内的 `/info`，以及最近 30 秒的 RTAB-Map 匹配事件或低方差 `/localization_pose`。这是操作界面的就绪判断，不能保证物理位置正确 |
| 导航门限 | 另需新鲜障碍观测和局部代价地图、可用 Nav2 动作服务、`/g1_cmd_vel_bridge/status` 在线并未阻塞，且没有活动目标 |

前端实时轮询间隔 245 ms，离线预览 1100 ms，后台标签暂停轮询。各客户端共用服务端索引 PNG 和点云缓存。为避免图层在请求途中更新而丢帧，每层最多保留 4 个不超过 512 KiB 的历史版本。只有启用且修订号变化的图层会再次下载，支持 HTTP deflate。左下角速率为当前浏览器收到的 API 响应体估算，不含 HTTP、TCP 和 DDS 开销。

## 地图与日志

- 默认库为 `~/.ros/g1_rgbd_map.db`。已有 RTAB-Map 数据库可以直接复制到 `~/.ros/g1_web/maps/名称.db`，文件名使用中文、英文字母、数字、短横线或下划线。请在数据库关闭后复制完整文件。新增地图后重新打开地图管理即可。若管理页提示缺少视觉词，栅格仍可能可见，视觉自动定位则可能失败。默认库和已选库禁止改名。
- 「地图管理」支持预览、导出二维 PNG、SQLite 备份、重命名和选用。PNG 仅作预览，不能替代定位数据库。已选名称保存在 `~/.ros/g1_web/selected`。
- 停止导航后才能切换或整理地图。「删除」把数据库移到 `~/.ros/g1_web/trash/`，删除已选地图会同时取消选择。回收站不会自动清空，名称保留，仍占用磁盘空间。在「回收站」中可恢复原文件。只有在其中确认「永久删除」才会删除文件，该操作不可撤销。
- 离线预览读取 RTAB-Map 0.22 的 `Admin.opt_map`。无保存栅格时等待实时地图，不影响定位数据库本身。
- 控制台在 `~/.ros/g1_web/logs/` 按 JSONL 记录控制来源、定位、任务结果、服务变化及部分导航节点的警告与错误。每个文件约 512 KiB，保留当前及 5 个历史文件。支持按级别筛选、检索、刷新、下载和清理历史。当前文件、系统日志和 ROS 原始日志不随清理删除。

```bash
journalctl --user -u g1-web.service -u g1-navigation.service -n 100 --no-pager
systemctl --user is-enabled g1-web.service
loginctl show-user "$USER" -p Linger
```

## 测试

运行集成测试时使用临时 HOME、独立域、仅本机通信、合成传感器和模拟 Nav2 动作服务，无速度发布器。测试涉及 TF、点云、栅格、代价更新、定位、导航反馈和取消、断流、直接访问控制接口、日志轮转和地图保护。

```bash
cd ~/spacemit_robot
source output/staging/setup.bash
ctest --test-dir output/build/ros2/application/humanoid -R '^g1_web$' --output-on-failure
```
