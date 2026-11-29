# rc27_l1_blue_v3

V3纯场地；本队L1、南北完整公共建塔区、完整L2和交接区。红蓝版本同几何，只换专属配色。坐标保持原场地中心，不镜像。

```bash
source /opt/ros/humble/setup.bash
source ./install/local_setup.bash
ros2 launch rc27_l1_blue_v3 field.launch.py
```

无界面可加`gui:=false`。Ctrl+C停止；关闭本场景Gazebo窗口也触发launch关闭其服务器。默认端口11415，可用`gazebo_master_uri`覆盖。未加载机器人、串口、Odin或导航。
