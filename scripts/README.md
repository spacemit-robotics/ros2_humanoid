# humanoid 脚本导航

以下命令均在 `humanoid` 包目录执行。

| 分类 | 说明 | 入口示例 |
| --- | --- | --- |
| [common](common/README.md) | 通用语音环境、ASR 后端及独立识别演示 | `python scripts/common/asr_simple.py -d 0 -r 48000` |
| [g1](g1/README.md) | Hiking 深度、RealSense 桥接、时间同步、图传及开机服务 | `python3 scripts/g1/view_hiking_depth.py` |
| [linglong](linglong/README.md) | ZMQ 与 WebSocket 语音动作控制 | `python scripts/linglong/asr_action_control.py --text '左手比心' --dry-run` |

灵龙动作消息格式见 [ZMQ 动作协议](linglong/ZMQ_ACTIONS.md)。
