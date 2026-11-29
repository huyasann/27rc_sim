# 仿真场地工具

## 场地 URDF 转 Gazebo 静态模型

在仓库根目录运行以下命令。转换器只用 Python 标准库。

```bash
python3 tools/field_conversion/convert_field.py
```

`tools/field_conversion/source/field.urdf` 附一个合成平台和圆柱，可换成自己的固定关节场景。每个 visual 要指定颜色，可用 box、cylinder、sphere、mesh。使用网格时，把资源放到旁边的 `source/meshes/`。同名网格应对应同一文件。

结果写入 `tools/field_conversion/generated/`。转换器合成固定关节位姿，为每个 visual 创建相同的 collision，并检查几何、位姿、颜色及复制网格的 SHA-256。薄装饰面也会有碰撞体，自制场景应单独核对装饰面是否该参与碰撞。附带样例会生成 2 个 link、2 个 visual 和 2 个 collision。

## Nav2 可选路径高度插件

`fishbot_terrain_planner` 使用 Navfn 规划平面路线，再按给定矩形区域中的平面方程更新每个路径点的 Z 坐标。障碍和通行性由 Navfn 及其代价地图决定，插件只负责写入高度。插件读取 YAML 时需要提供 `terrain_file`。从仓库根目录构建并取得合成样例路径：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/fishbot_terrain_planner --ignore-src -r -y
colcon build --packages-select fishbot_terrain_planner
source install/setup.bash
ros2 pkg prefix --share fishbot_terrain_planner
```

将下列参数并入使用方的 `planner_server`，把文件名改为上一个命令输出目录中的 `example_terrain.yaml` 的绝对路径。

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "fishbot_terrain_planner/TerrainNavfnPlanner"
      terrain_file: "/absolute/path/to/example_terrain.yaml"
```

矩形坐标与规划器的全局坐标系相同，重叠时取最高平面。原实现给 Z 设 0.01 m 下限，再叠加 0.001 m 偏移。合成样例的平地路径点会输出 0.011 m，坡道在 x=1.5 m 时输出 0.101 m。默认场景可直接运行，这个插件仅供自定义 Nav2 实验选用。
