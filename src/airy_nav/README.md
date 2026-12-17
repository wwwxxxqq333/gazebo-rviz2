# airy_nav

RoboSense Airy 96 线感知 + Nav2 导航链路，用于 4W4D 四轮独立驱动转向车。
本包负责 Airy 感知、多模式调度和 Nav2 配置；车体模型（URDF/xacro、控制器、
运动学节点）仍在 `manda_description`。

## 目录

```
airy_nav/
├── launch/
│   ├── airy_3d_sim.launch.py        一键启动（slam 开关切换建图/导航）
│   └── nav2_navigation.launch.py    Nav2 导航节点（动作/速度重映射）
├── config/
│   ├── nav2_airy_params.yaml        AMCL / Smac Hybrid-A* / MPPI Ackermann
│   ├── slam_toolbox_mapping.yaml    SLAM Toolbox 建图参数
│   ├── airy_mapping.rviz            建图 RViz（slam:=true）
│   ├── airy_navigation.rviz         导航 RViz（slam:=false，含 Navigation 2 面板）
│   └── maps/
│       ├── aquaponics_map_new.{yaml,pgm}  鱼池配套地图（尚无 map/manda 时的回退）
│       ├── map.{yaml,pgm}           旧地图（三柱测试场景）
│       └── obstacle_airy_slam.{yaml,pgm}  三柱场景 SLAM 验收地图
├── scripts/
│   ├── airy_pointcloud_filter.py    分部件自车剔除 + 导航/清除点云 + /scan 投影
│   ├── airy_multimode_dispatcher.py 多模式航段调度（公开 /navigate_to_pose）
│   └── save_slam_map.py             保存 /map 到 <workspace>/map/manda.{yaml,pgm}
└── worlds/aquaponics_map.world      规整八鱼池场景（默认世界）
```

最新 SLAM 地图统一保存到工作区根目录 `map/`：每次覆盖 `manda.yaml` 和
`manda.pgm`，导航默认加载这份最新地图（`<workspace>/map/manda.yaml`）；
尚未建图时回退到包内鱼池配套地图 `config/maps/aquaponics_map_new.yaml`。

## 双立柱倒挂支架与感知链路

按《Airy 双立柱支架三视图 / 孔位详图》建模：底板 120×270×8 mm 承载面为
原点 A（base_footprint x=0.217 m, z=0.3675 m），两根 30×30×467 mm 立柱中心
(0, ±0.1175, 0.2415) m（中心距 235 mm、柱间净宽 205 mm），上横梁
40×270×25 mm 中心 (0, 0, 0.4875) m，上横梁底面 z=0.8425 m 比仿真射线
起点 z=0.824641 m 高 17.9 mm；上安装板 176×78×5 mm（R34 鼻端、3×Ø3.3
通孔+Ø6.2×1.5 座孔、2×Ø3.0 定位孔），Airy 底座中心 B 在 A 前 108 mm
（x=0.325 m），T 槽顶到 Airy 贴合面 500 mm，总高 505 mm。

TF 链：`body -> airy_bracket_link -> airy_mount_link -> airy_link ->
airy_ray_link`（倒装 roll=π 仅在固定关节上）。`/rslidar_points` 原始帧为
`airy_ray_link`；`airy_pointcloud_filter.py` 按点云原始时间戳查 TF 转到
`base_footprint`，再用小包络分别剔除车壳、四个轮组、底板、左右立柱（分别
过滤，保留柱间通道与后方视野）、上横梁、安装板和 Airy 壳体：

| 话题 | 帧 | 内容 | 用途 |
|---|---|---|---|
| `/rslidar_points` | `airy_ray_link` | Gazebo 原始点云 | 调试 |
| `/rslidar_points_nav` | `base_footprint` | 去自车 + 丢弃地面（z≥0.12 m） | VoxelLayer 障碍标记（`airy` 源） |
| `/rslidar_points_clear` | `base_footprint` | 去自车 + 保留地面 | VoxelLayer 清除（`nav_clear` 源） |
| `/scan` | `laser_link` | 去自车点云 z∈[0.20,1.20] m 投影 | AMCL 定位 |

`nav_clear` 设置 `sensor_frame: airy_ray_link`，使 Nav2 从真实射线起点做
射线清除；`airy` 与 `nav_clear` 都只消费去自车点云，车身点不进入代价图
或定位扫描，被车身/立柱遮住的方向保持无有效回波。RViz 日常显示用
`/rslidar_points_nav`，原始 `/rslidar_points` 留作调试。

### 雷达倒装与 TF 检查（为什么倒放、如何转换）

Airy 在支架上是**有意倒装**的固定安装，不是 TF 错误：

- 支架顶部上安装板（`airy_mount_link`，base_footprint 下
  `(0.325, 0, 0.8675)` m）是 Airy 的贴合面；Airy 安装底面朝上、球罩/
  扫描窗口朝下。URDF 中 `airy_joint` 用固定 `rpy=(π, 0, 0)`（绕 X 轴
  翻转 180°）把网格倒过来：`airy_link` 的 +Z（光学轴）指向车体下方，
  +Y 指向右侧（`STEP +Y` 球罩方向 → `airy_link +Z` → 倒装后向下）；
  连接器位于 `-X`，倒装后指向车尾/车体内部，走线方向不变。
- 射线起点 `airy_ray_link` 在 `airy_link` 下 `(0, 0, +0.042859)` m，
  倒装后 base_footprint 高度为 `0.8675 - 0.042859 = 0.824641` m。Gazebo
  射线传感器 zero pose 挂在 `airy_ray_link`，垂直 FOV 0°~90°（对应
  `airy_ray_link +Z` 向下），故原始点云 `z_raw ≥ 0` 表示向下的距离。
- `laser_link` 没有挂在 `airy_link` 下，而是直接固定在 `body` 上
  `(0.325, 0, 0.824641)` m、`rpy=(0,0,0)`，是一个等效“水平正装”的虚拟
  扫描帧，供 AMCL/`/scan` 使用。

实测 TF（`tf2_echo`）：

| 变换 | 平移 (m) | 旋转 | 说明 |
|---|---|---|---|
| `base_footprint → airy_ray_link` | `(0.325, 0, 0.824641)` | `rpy=(π,0,0)`，quat `(1,0,0,0)`，矩阵 `diag(1,-1,-1)` | 倒装光学帧 |
| `airy_ray_link → laser_link` | `(0,0,0)` | `rpy=(-π,0,0)` | 反向再翻回 |
| `base_footprint → laser_link` | `(0.325, 0, 0.824641)` | `rpy=(0,0,0)`，单位旋转 | 正装扫描帧 |

原始点云 → 车体坐标的实际转换（TF 查表，不手写轴交换）：

```
p_base = R_rollπ · p_raw + [0.325, 0, 0.824641]
       = [x_raw + 0.325, -y_raw, 0.824641 - z_raw]
```

当前仿真实测（`/rslidar_points`，帧 `airy_ray_link`，23040 点）：

- 原始范围 `x∈[-2.806, 4.944]`、`y∈[-2.875, 2.876]`、`z∈[0.000, 0.825]`；
  `z_raw=0.825` 的地面正好位于射线起点下方 0.824641 m，说明倒装后
  `+Z` 向下；场景南侧柱子 `(0, -1.5)` 在原始点云里出现在 `y_raw≈+1.34`
  （`+Y` 为右），说明倒装把 Y 左右镜像——不做 TF 直接当作车体坐标会
  左右反、上下反。
- TF 转到 `base_footprint` 后范围 `x∈[-2.481, 5.269]`、
  `y∈[-2.876, 2.875]`、`z∈[0.000, 0.825]`，地面中值 `z=0.000` m；四墙
  内壁 `x=±3.875`、`y=±2.875` 与机器人 `x=-1.40` 的相对距离吻合。
- `airy_pointcloud_filter.py` 用点云原始 header stamp 查
  `base_footprint ← airy_ray_link` TF，再用小包络剔除自车；`/rslidar_points_nav`
  与 `/rslidar_points_clear` 均在 `base_footprint` 下输出；`/scan` 投影到
  `laser_link`，角度遵循 ROS 约定（0=正前，+逆时针=左）。

### 自车遮挡（雷达会不会扫到小车）

会，而且倒装后向下扫描的光线必然打到车体：原始 23040 点中实测 7916 点
（34.4%）落在自车包络内（WL100 车壳 5196、底板上方 1264、左右立柱各
769），射线起点以上为 0 点（倒装扫描只向下）。当前解决方式是在
`airy_pointcloud_filter.py` 中按部件设置 `exclusion_boxes`，逐点剔除后
再分流：

| 件 | 包络（base_footprint, m） |
|---|---|
| WL100 车壳/车轮 | x∈[-0.375,0.370], y∈[-0.260,0.260], z∈[0.127,0.373] + 四轮 |
| 支架底板 | x∈[0.154,0.280], y∈[-0.138,0.138], z∈[0.3645,0.3785] |
| 左右立柱（分开） | x∈[0.199,0.235], y∈[0.0995,0.1355] / [-0.1355,-0.0995], z∈[0.3725,0.8455] |
| 上横梁 | x∈[0.194,0.240], y∈[-0.138,0.138], z∈[0.8395,0.8705] |
| 安装板 + Airy 壳体 | x∈[0.180,0.362], y∈[-0.042,0.042], z∈[0.8265,0.8755] 等 |

剔除后 `/rslidar_points_nav`、`/rslidar_points_clear` 落在包络内的点数为 0，
`/scan` 只使用去自车点云；左右立柱分开剔除保留了柱间 205 mm 通道和后方
视野。Nav2 观测源 `sensor_frame: airy_ray_link` 保证体素清除从真实射线
起点出发，而标记源只消费去自车点云，因此自车点不会进入代价图/定位。

## 多模式调度

对外只有 `/navigate_to_pose` 一个入口（RViz、航点程序共用）。内部把
`bt_navigator` 的动作端点整体改名为 `/internal_navigate_to_pose`，调度器只在
远距段调用它；Nav2 的速度输出经 `velocity_smoother` 发到 `/nav2_cmd_vel`，
`/cmd_vel` 由调度器唯一发布。

| 模式码 | 名称 | 契约 |
|---|---|---|
| `0x01` | ACKERMANN | `vx >= 0`、`vy = 0`、`|wz| <= vx / 0.50`；前后轮反向转向 |
| `0x02` | CRAB | 四轮同向，`wz = 0`；方向折叠到 ±90°，必要时轮速反向 |
| `0x04` | SPIN | `vx = vy = 0`，只给 `wz`；0.05–0.20 rad/s 闭环 |

航段判定（用 `map -> base_footprint` 的当前位姿）：

```
d > 1.0 m                     FAR：先按规划路径前视方向对正（偏差>60° 时原地转到 10° 内），
                              Nav2 目标朝向取朝目标点方向；目标航向留给末端 0x04
0.03 < d <= 1.0, |dyaw|<=3°   近距同朝向：直达蟹行；若局部代价图扫掠判定直达受阻，
                              交给现有 Nav2 尝试一次侧边绕行（见下）
0.03 < d <= 1.0, |dyaw|> 3°   近距反向：先原地转到目标朝向，再蟹行
d <= 0.03 m                   只修朝向：超过 3° 原地旋转
```

近距绕行补丁（`_run_leg` / `_direct_crab_blocked`）：目标 < 1 m 且同朝向时，
先按当前局部代价图做车体足迹扫掠，判断直达蟹行路径是否被占；若直达受阻，
打印 `[NEAR] direct crab path blocked by local costmap; delegating once to Nav2 detour`，
状态置 `NEAR_DETOUR_NAV2`，调用既有 `_run_far()` 交给 Nav2 规划一次侧边绕行，
完成后仍走既有末端精修。原地旋转仍使用既有的 `_rotate_to` /
`_rotation_sweep_safe` 足迹扫掠，空间够就转。实测场景：测试柱
0.14×0.14×1.20 m 放在 `(-0.90, 0.22)`，机器人 `(-0.90, -0.45)` 朝向 0°
出生，目标 `(-0.15, 0.15, 0°)`（d=0.96 m，柱子正挡在近距直线上）：日志出现
`[NEAR] direct crab path blocked ... delegating once to Nav2 detour`，Nav2
规划路径长 1.00 m 绕开柱子，`[TAKEOVER] Nav2 coarse goal succeeded` 后末端
旋转+蟹行，最终 `=== leg 1: SUCCEEDED ===`（末端位置误差 0.019 m，yaw
-0.92°）。

远距段在以下任一条件接管到末端精修：

- `d <= 3 cm`
- `d <= 10 cm` 且 `|dyaw| > 3°` 且 `0 < vx_cmd < 0.006 m/s`
- `d <= 1 m` 且低速指令落入底盘死区、实测停住约 1 s
- Nav2 粗到点成功 / Nav2 退出

接管时先阻断速度、取消并等待 Nav2 动作退出、确认底盘停稳，再切模式。
末端先修 yaw 再修 XY，每次动作后停稳复测；旋转最多 1 次、蟹行最多 2 次；
只有 `XY <= 3 cm` 且 `|dyaw| <= 3°` 才返回 `SUCCEEDED`。

碰撞扫掠检查使用实测碰撞包络：车身 0.73 m × 0.28 m + 四轮碰撞球
R=0.1015 m（±0.24, ±0.19）→ 0.73 m × 0.583 m。对每个姿态遍历旋转/
平移扫掠范围内的代价图格子，只有 100（致命占用）算碰撞，99（内切膨胀）
不算。TF 超过 `tf_max_age`（默认 1.0 s 仿真时间）未更新时停车等待，
恢复后继续当前目标。

底盘在模式切换时先算目标轮角、驱动轮保持零速，等 `/joint_states` 四轮打角
到位后才给轮速（`/steer_ready`）。同模式内正常跟踪，转角突变超过 20° 时重新门控。

## 运行

```bash
cd ~/4w_4d/4w_4d-main
source /home/wxq/ros_local_overlay/setup_overlay.bash   # 本机免 sudo 依赖层
source install/setup.bash
ros2 launch airy_nav airy_3d_sim.launch.py
```

如果已用 apt 安装系统 ROS/Nav2 包，把第一行换成
`source /opt/ros/humble/setup.bash`。

启动参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `slam` | `false` | `true`：建图（SLAM Toolbox）；`false`：定位导航（AMCL + Nav2 + 调度器） |
| `map` | `<workspace>/map/manda.yaml`（存在时），否则 `config/maps/aquaponics_map_new.yaml` | 导航模式地图 YAML（`image` 可为同目录相对路径，启动时解析） |
| `initial_x` / `initial_y` | 同出生 `x`/`y` | AMCL 初始位姿（默认自动取出生点，启动即生效，无需点击 2D Pose Estimate） |
| `initial_yaw` | `0.0` | AMCL 初始航向（rad，自动生效） |
| `use_gui` | `true` | Gazebo 客户端 |
| `use_rviz` | `true` | RViz2 |
| `world` | `aquaponics_map.world` | Gazebo 世界（规整八鱼池场景） |
| `x` / `y` | `2.50` / `3.50` | 出生位姿（默认与鱼池地图对齐） |

## 建图 / 导航模式切换（slam 开关）

两种模式共用 Gazebo 场景、双立柱 URDF、Airy 点云过滤、`/scan`、底盘和里程计；
区别只在 10 s 定时器启动的定位/导航栈和 RViz 配置：

```bash
# 1) 建图：启动 SLAM Toolbox（读 /scan，发 /map 与 map->odom），不启动 AMCL/Nav2/调度器
ros2 launch airy_nav airy_3d_sim.launch.py slam:=true
# RViz 自动加载 airy_mapping.rviz（Fixed Frame=map，/map、/scan、RobotModel）
# 另开终端键盘控制（i 前进  , 后退  j 左转  l 右转  k 停止）：
ros2 run airy_nav airy_teleop.py
# /map 随行驶实时更新；静止时 /map 不更新属正常（minimum_travel_distance 0.15 m）

# 2) 保存最新地图：默认写入 <workspace>/map/manda.yaml 与 manda.pgm，
#    每次覆盖上一份（先写临时文件再原子替换，保存失败不会破坏旧图）
ros2 run airy_nav save_slam_map.py
# 可选：指定其它输出目录或文件名
ros2 run airy_nav save_slam_map.py --map-dir /path/to/map --name manda

# 3) 导航：默认自动加载最新 map/manda.yaml（尚未建图时回退鱼池配套地图）
ros2 launch airy_nav airy_3d_sim.launch.py
# RViz 自动加载 airy_navigation.rviz（Fixed Frame=map，Map、Local Costmap、Path、
# 2D Pose Estimate、Nav2 Goal、Navigation 2 面板）

# 4) 显式指定地图导航
ros2 launch airy_nav airy_3d_sim.launch.py slam:=false \
  map:=$PWD/map/manda.yaml
```

- 建图模式：`slam_toolbox_mapping.yaml` 中 `odom_frame: odom`、`map_frame: map`、
  `base_frame: base_footprint`、`scan_topic: /scan`、`resolution: 0.05`、
  `minimum_travel_distance/heading: 0.15`（静止时 `/map` 不更新，移动后更新），
  `map_update_interval: 1.0`。机器人静止时 `/map` 不增长属正常。
- 地图保存：`save_slam_map.py` 调用 `nav2_map_server map_saver_cli` 读取 `/map`，
  保存到 `map/manda.yaml` + `map/manda.pgm`，并把 YAML `image` 字段归一化为同目录
  相对文件名 `manda.pgm`；导航启动时 `_resolve_map_yaml` 会解析为绝对路径。
- 导航模式：`nav2_bringup/localization_launch.py` 启动 map_server/AMCL（加载 `map`
  参数指向的地图），再启动 `nav2_navigation.launch.py`，3 s 启动调度器。
  `slam:=false` 默认优先加载 `<workspace>/map/manda.yaml`；不存在时回退到
  `config/maps/aquaponics_map_new.yaml`（771×336，0.05 m/格，
  origin `[-34.3, -7.05, 0]`，与 `aquaponics_map.world` 对齐）。
- 参数：巡航速度（Ackermann）限制为 **0.40 m/s**（MPPI `vx_max`、
  `velocity_smoother.max_velocity` 与调度器 `ack_vx_max` 同步）；局部/全局代价图
  `inflation_layer.inflation_radius` 与 MPPI `ObstaclesCritic.inflation_radius`
  为 **0.30 m**；末端原地旋转（0x04，0.05–0.20 rad/s）和蟹行（0x02，
  0.02–0.05 m/s）速度保持不变。
- 导航 RViz 配置包含 `nav2_rviz_plugins/Navigation 2` 面板：Airy 的
  `Nav2 Goal` 工具只更新全局 `GoalUpdater`，真正把目标发给
  `/navigate_to_pose` 动作客户端的是该面板；缺少面板时点击 Nav2 Goal 不会
  发目标。`2D Pose Estimate` 发 `/initialpose` 给 AMCL，仅在需要手动纠偏时使用。
- 导航启动时 `set_initial_pose: true` + `always_reset_initial_pose: true` 会
  自动把出生位姿（默认 `2.50, 3.50, 0`）作为 AMCL 初始位姿，日志可见
  `initialPoseReceived` / `Setting pose ... 2.500 3.500 0.000`，正常流程无需
  每次点击 `2D Pose Estimate`。
- 模式切换验收和截图见 `docs/slam_switch/README.md`。

在 RViz 用 **Nav2 Goal** 点目标即可（工具栏点击一次，再在地图上拖动设朝向）。
观测话题：

- `/motion_mode`：当前模式码 0x01/0x02/0x04
- `/steer_ready`：四轮是否已打角到位
- `/wheel_angles`：四轮实测转角（度）
- `/dispatch_state`：调度阶段文本

每段轨迹保存在 `/tmp/airy_dispatch/leg_XX_*.csv` 与 `*_summary.txt`。

## 关键参数

- `airy_pointcloud_filter.py`
  - `scan_bins: 360`、`min_nav_height: 0.12`（nav 云丢弃地面点；clear 云保留地面供射线清除）
  - 输入点云按自身 header stamp 查 `base_footprint <- airy_ray_link` TF，再转到车体系
  - `restamp_to_now: false`（保持传感器原始时间戳，保证 AMCL/代价图按测量时刻查 TF）
- `nav2_airy_params.yaml`
  - `SmacPlannerHybrid` + `motion_model_for_search: DUBIN` + `minimum_turning_radius: 0.50`
  - MPPI `motion_model: Ackermann`、`AckermannConstraints.min_turning_r: 0.50`
  - 速度：MPPI `vx_max: 0.40`、`velocity_smoother.max_velocity: [0.40, 0.0, 1.00]`、
    调度器 `ack_vx_max: 0.40`；原地旋转（0x04）与蟹行（0x02）限速不变
  - 膨胀：局部/全局 `inflation_layer.inflation_radius: 0.30`、MPPI
    `ObstaclesCritic.inflation_radius: 0.30`（`cost_scaling_factor: 2.0` 不变；
    `footprint_padding: 0.0`，避免默认 0.01 m padding 使内切半径 0.302 m
    大于 0.30 m 膨胀半径触发 Nav2 告警）
  - AMCL 每帧更新（`update_min_d/a: 0`），带少量随机粒子恢复
  - `VoxelLayer`：`z_resolution: 0.125`、`z_voxels: 16`（Humble 上限）、`origin_z: -0.20`
  - 观测源 `airy`（标记，/rslidar_points_nav，`min_obstacle_height: 0.15`）+
    `nav_clear`（仅清除，/rslidar_points_clear，`sensor_frame: airy_ray_link`，
    `min_obstacle_height: -0.20`，让地面射线从实际雷达起点清除低矮障碍体素）
  - 代价图足迹：`[[0.370, 0.2915], [0.370, -0.2915], [-0.370, -0.2915], [-0.370, 0.2915]]`
- `fwids_vehicle.xacro`：Airy 240 水平采样 × 96 线、5 Hz（240×96 比 300×96
  的 RTF 高约 10%，控制环无超时告警，低箱与旋转精度不受影响）
- `fwids_kinematic_controller.py`
  - `0x01` 曲率夹紧 `|wz| <= vx / min_turning_radius`
  - `0x02` 方向折叠 `±90°`、轮速反向
  - `0x04` 只允许 `wz`
  - 模式切换门控 + 20° 突变重门控

## 已知限制

- 全局代价图的 `INSCRIBED_INFLATED_OBSTACLE`（值 99）会按足迹内切半径外扩；
  Smac Hybrid-A* 把起点/目标落在 99 环内视为碰撞，会出现 `Starting point in
  lethal space` 或 `no valid path found`。本次新建地图上验收时，起点/目标需
  离墙或柱子约 0.6–0.7 m 以上净空（例如验收用的 `(2.40,0.80)`、
  `(2.60,1.80)`、`(0.80,0.80)`）；长期可缩小全局代价图足迹或调整
  `inflation_radius`/`cost_scaling_factor`，局部避障仍由 VoxelLayer + 足迹扫掠
  负责。
- 近距绕行补丁只在“目标 < 1 m 且直达蟹行路径被局部代价图阻挡”时触发一次
  Nav2 绕行；如果目标/起点本身落在全局代价图的 99 环内导致 Nav2 规划失败，
  仍需按上一条给足净空。
- SLAM Toolbox 启动时打印 `minimum laser range setting (0.1 m) exceeds the
  capabilities of the used Lidar (0.2 m)` 为参数提示，不影响建图；另
  `slam_toolbox_mapping.yaml` 里 `min_laser_range: 0.05` 与 `/scan` 的
  `range_min: 0.15` 均小于实际盲区。
- 240×96 稀疏采样下，VoxelLayer 的 3D Bresenham 清除在移除较大目标后可能
  在个别体素列残留少量旧标记（需机器人移动/滚动窗口刷新后清除）。
- AMCL 在长距离快速段偶发 180° 误锁；已通过更高的扫描/波束分辨率与
  `recovery_alpha_*` 改善；换图后初始位姿自动取出生位姿，必要时仍可手点
  2D Pose Estimate 纠偏。
- 本机远程 X/Wayland 会话无法 `XGetImage` 读回 RViz OpenGL 视口（截图为黑），
  `docs/slam_switch/rviz_*.png` 采用“真实 RViz 界面截图 + 按实时话题数据软件
  渲染的 3D 视口”合成；RViz 配置本身已在真实 RViz 中加载验证（Global Status
  Ok、Fixed Frame map、Scale 100、Navigation 2 面板 active）。
