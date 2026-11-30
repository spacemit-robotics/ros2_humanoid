# humanoid

ROS 2 人形机器人控制集成。保留按用途划分的目录，在各目录内部按
`common`（共享）、`g1`（宇树 G1）、`linglong`（灵龙）归类；仅创建有实际文件的分类。

```text
humanoid/
├── src/
│   ├── common/    # operator 客户端工具、通用速度桥接、TF 转里程计
│   ├── g1/        # G1 速度桥接和身体 TF
│   └── linglong/  # 灵龙头部 TF
├── launch/
│   ├── g1/
│   └── linglong/
├── config/
│   ├── g1/
│   └── linglong/
├── scripts/
│   ├── common/    # ASR 后端及独立语音识别演示
│   ├── g1/        # 深度、时间同步、图传及 systemd 服务
│   └── linglong/  # 语音动作控制及 ZMQ 协议
├── assets/common/ # 共享提示音
├── tests/g1/      # G1 TF、时间同步和深度桥接测试
└── resource/      # ROS 包标记
```

- [G1 使用说明](README_g1.md)
- [灵龙使用说明](README_linglong.md)
- [脚本导航](scripts/README.md)
- [G1 SLAM 与导航](slam_nav2_g1.md)
- [灵龙 SLAM 与导航](slam_nav2_linglong.md)

本次分类保留单一 `humanoid` ROS 包。构建入口仍为根目录的 `CMakeLists.txt`
和 `package.xml`；安装后的 launch、config、可执行程序和提示音仍使用原有位置，
现有 `ros2 launch humanoid ...` 与 `ros2 run humanoid ...` 命令不变。
直接从源码执行 Python 脚本时，请使用分类后的新路径。
