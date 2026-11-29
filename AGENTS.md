# RC27 仿真工作区行为约定

在自己的开发检出中运行 `git status -sb` 核对分支和已有改动。共用的 `simulation/use` 用来运行已合入的场景。队友共用 MIX 桌面时，一人持有该轮启动终端，其他人可同时改各自的代码、观察同一窗口。

| 任务 | 先读 | 怎样验证 |
| --- | --- | --- |
| 首次构建、启动或复现交接区场景 | [安装与启动](README.md)、[组合场景入口](src/rc27_mix_sim/launch/transfer.launch.py) | 按所测提交的 README 设置 ROS 域和本机通信参数，先检查该入口使用的 Gazebo 端口。MIX 桌面的可见终端前台启动 Gazebo 和 RViz；已有会话占用时协调使用，保留其他队友的进程。 |
| 改红蓝半场、交接区或地标 TF | [红方说明](src/rc27_l1_red_v3/docs/README.md)、[蓝方说明](src/rc27_l1_blue_v3/docs/README.md)、[红方关键帧](src/rc27_l1_red_v3/config/key_frames.json)、[蓝方关键帧](src/rc27_l1_blue_v3/config/key_frames.json) | 两套半场按相同布局、各自队色维护。核对改动涉及的可视几何、碰撞几何、地标与轴向，在 Gazebo 和 RViz 中检查对应位置。 |
| 改仿真点云、RGB、IMU、车身 TF 或 RViz 显示 | [场景与话题表](README.md)、[传感器所在世界](src/rc27_mix_sim/worlds/red_transfer.sdf)、[RViz 配置](src/rc27_mix_sim/rviz/transfer.rviz) | 核对发布与订阅的实际话题、frame 和仿真时间，检查一帧数据和对应 TF。报告中标明 Gazebo 真值与算法估计各自的来源。 |
| 转换场地资源或改可选 Nav2 地形插件 | [工具说明与示例](docs/simulation_tools.md) | 转换后核对几何、碰撞体和资源引用；插件改动按说明构建，检查插件可加载及输出路径高度。 |
| 提交 PR | [团队协作说明](README.md)、[PR 模板](.github/pull_request_template.md) | 填基线、测试提交、启动命令、实际观测和验证范围。公开提交限可分发的源码、模型、配置和合成样例；实车 bag、设备凭据、私有标定及内部路径按队内渠道管理。 |

场景验收在图形桌面同时观察 Gazebo 和 RViz。关闭本轮窗口或在持有终端按 Ctrl+C 后核验本轮清理。只做静态几何、接口或单元检查时按实际范围记录。
