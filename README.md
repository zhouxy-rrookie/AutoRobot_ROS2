# robospace

ROS 2 Humble 工作区，包含：

- MID-360 雷达驱动
- FAST-LIO 实时建图 / 定位
- 点云地图重定位
- 全局实时位姿输出

## 编译

```bash
cd /home/ek/robospace
./build.sh
source install/setup.bash
```

使用前先检查 `src/mid360/config/mid360.json`，确保 MID-360 网络配置正确。

## 最常用命令

建图：

```bash
./run_mapping.sh
```

保存地图：

```bash
ros2 service call /fastlio2/save_map std_srvs/srv/Trigger {}
```

默认保存到：

```bash
/tmp/mid360_fastlio_map.pcd
```

启动全局定位：

```bash
./run_global_localization.sh /tmp/mid360_fastlio_map.pcd
```

在 RViz 中：

- 重定位前 `Fixed Frame = odom`
- 显示 `/world_cloud`
- 用 `2D Pose Estimate` 发布 `/initialpose`

然后触发重定位：

```bash
source /opt/ros/humble/setup.bash
source /home/ek/robospace/install/setup.bash
ros2 service call /relocalize std_srvs/srv/Trigger {}
```

成功后：

- 把 `Fixed Frame` 改成 `map`
- 持续查看全局位姿：

```bash
./print_pose.sh
```

## 坐标系说明

- `odom`：FAST-LIO 的局部坐标系，建图时主要看它
- `map`：全局地图坐标系，重定位成功后再看它

关系是：

```text
map -> odom -> mid360_frame
```

## 只看原始雷达点云

```bash
source /opt/ros/humble/setup.bash
source /home/ek/robospace/install/setup.bash
ros2 launch mid360 mid360_with_rviz.launch.py
```

RViz 建议：

- `Fixed Frame = mid360_frame`
- `PointCloud2 = /livox/lidar`
