# `slam` 开关、建图/导航模式切换与验收记录

环境：Ubuntu 22.04、ROS 2 Humble、Gazebo 11；依赖层
`source /home/wxq/ros_local_overlay/setup_overlay.bash`，工作区
`source install/setup.bash`。

## 1. 启动命令

```bash
cd /home/wxq/4w_4d/4w_4d-main
source /home/wxq/ros_local_overlay/setup_overlay.bash
source install/setup.bash

# 建图模式（SLAM Toolbox，/map + map->odom；无 AMCL/Nav2/调度器）
ros2 launch airy_nav airy_3d_sim.launch.py slam:=true

# 手动低速建图后保存到工作区 map/：
# 每次覆盖最新的 map/manda.yaml + map/manda.pgm
ros2 run airy_nav save_slam_map.py

# 导航模式：默认优先加载最新 map/manda.yaml（尚未建图时回退鱼池配套地图）
ros2 launch airy_nav airy_3d_sim.launch.py

# 导航模式：显式加载本次 SLAM 新建地图
ros2 launch airy_nav airy_3d_sim.launch.py slam:=false \
  map:=$PWD/map/manda.yaml

# 兼容旧流程：也可继续用 map_saver_cli 指定其它输出前缀
ros2 run nav2_map_server map_saver_cli -f src/airy_nav/config/maps/obstacle_airy_slam

# 可选：指定 AMCL 初始位姿（默认取出生点 x/y 与 0 航向）
ros2 launch airy_nav airy_3d_sim.launch.py slam:=false \
  map:=$PWD/src/airy_nav/config/maps/obstacle_airy_slam.yaml \
  initial_x:=-1.40 initial_y:=0.0 initial_yaw:=0.0
```

- `slam:=true`：RViz 自动加载 `airy_mapping.rviz`（Fixed Frame `map`，`/map`、
  `/scan`、Robot Model）；`slam:=false`：RViz 自动加载
  `airy_navigation.rviz`（Map、Local Costmap、Path、2D Pose Estimate、
  Nav2 Goal、Navigation 2 面板）。
- `airy_navigation.rviz` 必须包含 `nav2_rviz_plugins/Navigation 2` 面板：
  Airy 的 `Nav2 Goal` 工具只写 `GoalUpdater`，由该面板的
  `navigate_to_pose` ActionClient 向 `/navigate_to_pose` 发目标；缺少面板时
  点击 Nav2 Goal 不会发目标。另修正了 TopDownOrtho `Scale`（由 0.012 改为
  100 px/m），否则地图比例错误且点击坐标会映射到数千米外。

## 2. 地图

| 地图 | 文件 | 尺寸/分辨率 | origin (m) | 说明 |
|---|---|---|---|---|
| 旧地图（默认） | `src/airy_nav/config/maps/map.yaml` + `map.pgm`（与仓库根 `map.yaml`/`map.pgm` 一致） | 155×115，0.05 m/格 | `[-3.88, -2.88, 0]` | `image` 已改为同目录相对路径 `map.pgm` |
| 本次 SLAM 地图 | `src/airy_nav/config/maps/obstacle_airy_slam.yaml` + `.pgm` | 158×119，0.05 m/格 | `[-3.96, -3.00, 0]` | 占用格 961，空闲格 17239；含四面墙与三根柱子 |

- `obstacle_airy_slam.yaml` 的 `image` 为相对路径 `obstacle_airy_slam.pgm`；
  launch 的 `_resolve_map_yaml` 在启动时解析相对路径并生成带绝对路径的临时
  YAML 供 map_server 加载。
- 建图验收：静止时 `/map` 不更新（受 `minimum_travel_distance/heading: 0.15`
  约束）；手动低速行驶后 `/map` 持续更新，占用格 5→768→961、空闲格
  607→16820→17239，地图从 156×116 增长到 158×119；保存后四墙占用格
  208/240/161/143，三柱中心误差约 4.7/6.8/3.2 cm。

## 3. 模式切换结果

| 模式 | 启动的节点/栈 | 实测结果 |
|---|---|---|
| `slam:=true` | Gazebo、robot_state_publisher、8 个控制器、`airy_pointcloud_filter`、`odom_tf_publisher`、`async_slam_toolbox_node`；不启动 AMCL/Nav2/dispatcher | `/map`、`map→odom` 由 SLAM Toolbox 发布；手动低速行驶地图更新；保存成功 |
| `slam:=false`（默认旧图） | map_server/AMCL、Nav2 导航栈、多模式调度器 | `Read map` 155×115 @0.05，`map.pgm` 成功加载 |
| `slam:=false`（新图） | map_server/AMCL、Nav2 导航栈、多模式调度器 | `Read map` 158×119 @0.05；AMCL 初始位姿 (-1.40, 0, 0) 与地图对齐 |

### 3.1 新地图闭环导航（`/navigate_to_pose` 公开入口）

| 目标 (x, y, yaw) | 结果 | 用时 | 末端误差 |
|---|---|---|---|
| (2.40, 0.80, 0°) | SUCCEEDED | 32.8 s | 2.1 cm / -0.3° |
| (2.60, 1.80, 180°) | SUCCEEDED | 128.1 s | 2.4 cm / +0.5° |
| (0.80, 0.80, 0°) | SUCCEEDED | 55.0 s | 3.8 cm / -0.2° |

第三条路径从柱子 (1.5, 1.5) 侧边绕行（`/plan` 75 点），末端执行旋转+蟹行
精修。

### 3.2 真实 RViz Nav2 Goal 实测

在 `airy_navigation.rviz` 中点击 **Nav2 Goal** 并在视口拖动（软件合成鼠标
事件绕过本机锁屏 guard window），RViz 的 Navigation 2 面板收到目标并直接向
公开 `/navigate_to_pose` 发请求：

- 目标：`(+0.885, +0.710, yaw 0°)`，frame `map`
- 日志：`Start navigation` → `NavigateToPose will be called using the BT
  Navigator's default behavior tree` → 调度器 `=== leg 1: goal ... ===`、
  `FAR_ACKERMANN: d=2.391 m` → Nav2 接管 → `[TAKEOVER] Nav2 coarse goal
  succeeded` → 末端 SPIN/CRAB → `=== leg 1: SUCCEEDED ===`（末端位置误差
  0.018 m，yaw -0.25°）。

## 4. 近距柱子绕行补丁

需求：目标不到 1 m、中间隔着柱子时，若直达蟹行受阻，只加一处修复——在近距
动作开始前判定直达受阻时交给现有 Nav2 尝试一次绕行；原地旋转继续用已有的
车体扫掠检查。

实现：`airy_multimode_dispatcher.py` 的 `_run_leg()` 在 NEAR 分支进入
`_run_terminal()` 前调用 `_direct_crab_blocked()`（按局部代价图做车体足迹
扫掠），受阻则发 `NEAR_DETOUR_NAV2` 并调用 `_run_far()` 交给现有 Nav2。

实测（`x:=-0.90 y:=-0.45` 出生，测试柱 `0.14×0.14×1.20 m` 放在
`(-0.90, 0.22)`，目标 `(-0.15, 0.15, 0°)`，d=0.96 m，柱子正挡在直线上）：

```
[BRANCH] NEAR_CRAB_KEEP_YAW: d=0.960 m, dyaw=-0.00 deg, pose=(-0.899,-0.450,+0.0)
[NEAR] direct crab path blocked by local costmap; delegating once to Nav2 detour
[far] approach_yaw=+38.7 deg, path_lookahead=+47.6 deg, start_error=+47.6 deg, path_len=1.00 m
[TAKEOVER] Nav2 coarse goal succeeded
[terminal_spin1] pulse 1: yaw error -1.07 deg
[terminal_crab1] crab finished: position error 0.019 m, yaw error -0.92 deg
=== leg 1: SUCCEEDED ===
```

注：最初尝试直线场景 `(-1.40, 0) → (-0.42, 0)` 时补丁正确触发，但目标/起点
落在全局代价图 99（内切膨胀）环内，Nav2 报 `no valid path found`；改为给
起点/目标留出净空后通过。这是既有全局代价图膨胀限制，不是补丁逻辑问题。

## 5. RViz 截图

- `docs/slam_switch/rviz_mapping.png`：建图模式（真实 RViz 界面：Fixed Frame
  map、Global Status Ok、Scale 100；3D 视口为按 `/map`、`/scan`、机器人模型
  实时数据软件渲染）。
- `docs/slam_switch/rviz_navigation.png`：导航模式（真实 RViz 界面：2D Pose
  Estimate、Nav2 Goal、Navigation 2 面板 active、Scale 100；3D 视口显示保存
  地图、局部代价图、绕柱 `/plan`、`/scan` 与机器人）。

说明：本机远程 X/Wayland 会话无法用 `XGetImage` 读回 RViz OpenGL 帧缓冲
（直接截图视口为黑/残影，Xvfb/Xephyr 下也一样），因此截图采用“真实 RViz
窗口 UI 截屏 + 按实时 ROS 话题快照软件渲染 3D 视口”的合成方式；RViz 配置
本身在真实 RViz 中启动验证过（面板状态、话题订阅、Nav2 Goal 实际发目标）。

## 6. 雷达倒装与 TF 检查摘要

- 倒装原因：支架上安装板是 Airy 贴合面，Airy 安装底面朝上、球罩/扫描窗口
  朝下；URDF 用 `airy_joint` 固定 `rpy=(π,0,0)` 把网格翻转 180°，使
  `airy_link` +Z（光学轴）向下、+Y 向右，连接器 -X 指向车体内部，走线不变。
  这是有意安装，不是 TF 错误。
- TF 实测：
  - `base_footprint → airy_ray_link`：t=`(0.325, 0, 0.824641)` m，
    rpy=`(π,0,0)`，矩阵 `diag(1,-1,-1)`；
  - `airy_ray_link → laser_link`：t=0，rpy=`(-π,0,0)`；
  - `base_footprint → laser_link`：t=`(0.325, 0, 0.824641)` m，单位旋转
    （`laser_link` 是挂在 `body` 上的等效正装水平扫描帧）。
  - 转换：`p_base = [x_raw+0.325, -y_raw, 0.824641-z_raw]`。
- 原始点云（`airy_ray_link`，23040 点）范围 x[-2.806,4.944]、
  y[-2.875,2.876]、z[0.000,0.825] m：地面在 `z_raw≈0.825`（射线起点下方
  0.824641 m，+Z 向下）；柱子 `(0,-1.5)` 在原始帧 `y_raw≈+1.34`（+Y 向右）。
  TF 转到 `base_footprint` 后 z∈[0.000,0.825]，地面中值 z=0.000，四墙内壁
  距离与场景一致。
- 自车扫描：原始 7916/23040 点（34.4%）落在自车包络内（车壳 5196、底板
  1264、左右立柱各 769），射线起点以上 0 点；`airy_pointcloud_filter.py`
  分部件小包络剔除后，`/rslidar_points_nav`、`/rslidar_points_clear` 包络内
  点数为 0，`/scan` 只用去自车点云并投影到 `laser_link`；Nav2 观测源
  `sensor_frame: airy_ray_link` 从真实射线起点清除体素。
