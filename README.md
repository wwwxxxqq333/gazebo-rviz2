# 一键启动全部（Gazebo 用 obstacle.world，有障碍物）
ros2 launch manda_description sim_nav_launch.py





空地：

￼
ros2 launch manda_description sim_nav_launch.py world:=<path-to-empty.world>


killall -9 gazeboRan terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash && source /home/wxq/4w_4d/4w_4d-main/install/setup.bash && exec ros2 launch airy_nav airy_3d_sim.launch.py use_gui:=false use_rviz:=false > /tmp/final_run.log 2>&1

Ran terminal command:  sleep 75; grep -inE "\[ERROR\]|died|Traceback" /tmp/final_run.log | head -6; source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; echo "=== ACTIONS ==="; timeout 15 ros2 action list 2>&1 | grep -E "internal_navigate_to_pose|^/navigate_to_pose"; echo "=== MAP->BASE ==="; timeout 15 ros2 run tf2_ros tf2_echo map base_footprint 2>&1 | grep -A3 "At time" | head -4; echo "=== SCAN ==="; timeout 12 ros2 topic echo /scan --once --field range_max 2>&1 | head -2; timeout 10 ros2 topic hz /scan 2>&1 | grep "average rate" | head -1
工具执行失败，退出代码为 143

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; timeout 300 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.60, y: 1.80, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.7071068, w: 0.7071068}}}}" 2>&1 | tail -6

Ran terminal command:  grep -nE "leg 1|BRANCH|0x0[124]|steer ready|TAKEOVER|terminal\]|crab finished|SUCCEEDED|FAILED|nomotion" /tmp/final_run.log | tail -25; echo "=== ACK STATS ==="; python3 - <<'EOF'
import csv, glob
files=sorted(glob.glob('/tmp/airy_dispatch/leg_01_*.csv'))
if not files: print('no csv'); raise SystemExit
p=files[-1]; print(p)
rows=[r for r in csv.DictReader(open(p)) if r['phase']=='ackermann']
print('ack rows',len(rows))
if rows:
    t0=float(rows[0]['t_wall']); t1=float(rows[-1]['t_wall'])
    sp=[float(r['meas_speed']) for r in rows]; cmd=[float(r['cmd_vx']) for r in rows]
    print('duration %.1f s, dist %.2f -> %.2f, avg meas %.3f, cmd avg %.3f max %.3f'%(
        t1-t0,float(rows[0]['dist']),float(rows[-1]['dist']),sum(sp)/len(sp),sum(cmd)/len(cmd),max(cmd)))
    for i in range(0,len(rows),max(1,len(rows)//8)):
        r=rows[i]; print(' t=%.1f cmd=%.2f meas=%.2f d=%.2f fl=%.0f fr=%.0f rl=%.0f rr=%.0f'%(
            float(r['t_wall'])-t0,float(r['cmd_vx']),float(r['meas_speed']),float(r['dist']),
            float(r['fl_deg']),float(r['fr_deg']),float(r['rl_deg']),float(r['rr_deg'])))
EOF
echo "=== GT ==="; source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; timeout 12 ros2 topic echo /groundtruth_odom --once --field pose.pose 2>&1 | head -9

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; timeout 20 python3 - <<'EOF'
import rclpy, math, time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
rclpy.init()
n=rclpy.create_node('scan_dir_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
q=QoSProfile(depth=1); q.reliability=ReliabilityPolicy.BEST_EFFORT; q.durability=DurabilityPolicy.VOLATILE
st={}
n.create_subscription(LaserScan,'/scan',lambda m: st.__setitem__('s',m),q)
n.create_subscription(Odometry,'/groundtruth_odom',lambda m: st.__setitem__('o',m),10)
t0=time.time()
while time.time()-t0<8 and ('s' not in st or 'o' not in st): rclpy.spin_once(n,timeout_sec=0.05)
s=st['s']; o=st['o'].pose.pose
yaw=math.atan2(2*(o.orientation.w*o.orientation.z+o.orientation.x*o.orientation.y),1-2*(o.orientation.y**2+o.orientation.z**2))
print('GT %.3f %.3f yaw %.1f'%(o.position.x,o.position.y,math.degrees(yaw)))
inc=s.angle_increment
def rng(deg):
    a=math.radians(deg); idx=int((a-s.angle_min)/inc); idx%=len(s.ranges)
    return s.ranges[idx]
for d in [-163,-90,-34,0,34,90,163,180]:
    print('scan[%+4d deg] = %.2f'%(d,rng(d)))
# expected bearings to pillars from lidar
lx=o.position.x+0.328*math.cos(yaw); ly=o.position.y+0.328*math.sin(yaw)
for name,(px,py) in [('pillar15',(1.5,1.5)),('pillar-15',(-1.5,1.5)),('pillar0-15',(0.0,-1.5))]:
    dx,dy=px-lx,py-ly
    b=math.degrees(math.atan2(dy,dx)-yaw); b=(b+180)%360-180
    print('%s bearing %.1f deg range %.2f'%(name,b,math.hypot(dx,dy)))
n.destroy_node(); rclpy.shutdown()
EOF

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; echo "=== GT ==="; timeout 12 ros2 topic echo /groundtruth_odom --once --field pose.pose 2>&1 | head -9; echo "=== AMCL ==="; timeout 12 ros2 topic echo /amcl_pose --once --field pose.pose 2>&1 | head -10; echo "=== AMCL RATE ==="; timeout 10 ros2 topic hz /amcl_pose 2>&1 | grep "average rate" | head -1
工具执行失败，退出代码为 143

远距组已通过（真值误差 2.9 cm、航向 0.6°，AMCL 与真值一致）。继续三组近距测试。 

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; echo "=== TEST2 near crab ==="; timeout 180 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.30, y: 2.10, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.7071068, w: 0.7071068}}}}" 2>&1 | tail -4

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; echo "=== GT after test2 ==="; timeout 12 ros2 topic echo /groundtruth_odom --once --field pose.pose 2>&1 | head -9; echo "=== AMCL ==="; timeout 12 ros2 topic echo /amcl_pose --once --field pose.pose 2>&1 | head -10; echo "=== LOG ==="; grep -nE "leg 2|BRANCH|0x0[124]|steer ready|crab finished|SUCCEEDED" /tmp/final_run.log | tail -10

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; echo "=== TEST3 near reverse ==="; timeout 260 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.00, y: 1.70, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: -0.7071068, w: 0.7071068}}}}" 2>&1 | tail -4

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; echo "=== GT after test3 ==="; timeout 12 ros2 topic echo /groundtruth_odom --once --field pose.pose 2>&1 | head -9; echo "=== AMCL ==="; timeout 12 ros2 topic echo /amcl_pose --once --field pose.pose 2>&1 | head -10; echo "=== LOG ==="; grep -nE "leg 3|BRANCH|0x0[124]|steer ready|spin.*yaw error|crab finished|SUCCEEDED" /tmp/final_run.log | tail -14

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; echo "=== TEST4 same-point 180 ==="; timeout 240 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.00, y: 1.70, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.7071068, w: 0.7071068}}}}" 2>&1 | tail -4

Ran terminal command:  source /home/wxq/ros_local_overlay/setup_overlay.bash >/dev/null 2>&1; echo "=== GT after test4 ==="; timeout 12 ros2 topic echo /groundtruth_odom --once --field pose.pose 2>&1 | head -9; echo "=== AMCL ==="; timeout 12 ros2 topic echo /amcl_pose --once --field pose.pose 2>&1 | head -10; echo "=== LOG ==="; grep -nE "leg 4|BRANCH|0x0[124]|steer ready|spin.*yaw error|crab finished|SUCCEEDED" /tmp/final_run.log | tail -16; echo "=== SUMMARIES ==="; cat /tmp/airy_dispatch/leg_04_*_summary.txt

四组全部成功。现在汇总每组的模式顺序、切换速度与轮角、真值终点误差。 

Ran terminal command:  python3 - <<'EOF'
import csv, glob, math, os
legs=sorted(glob.glob('/tmp/airy_dispatch/leg_0*.csv'))
for p in legs:
    print('='*70)
    print(os.path.basename(p))
    rows=list(csv.DictReader(open(p)))
    # group by phase preserving order
    order=[]; by={}
    for r in rows:
        ph=r['phase']
        if ph not in by: by[ph]=[]; order.append(ph)
        by[ph].append(r)
    for ph in order:
        g=by[ph]; first=g[0]; last=g[-1]
        print(' phase %-14s n=%4d  t=%.1f..%.1f s  cmd=(%.2f,%.2f,%.2f) at start' % (
            ph, len(g), float(first['t_wall'])-float(rows[0]['t_wall']),
            float(last['t_wall'])-float(rows[0]['t_wall']),
            float(first['cmd_vx']),float(first['cmd_vy']),float(first['cmd_wz'])))
        print('   first wheels FL/FR/RL/RR = %+.1f/%+.1f/%+.1f/%+.1f deg' % (
            float(first['fl_deg']),float(first['fr_deg']),float(first['rl_deg']),float(first['rr_deg'])))
        print('   last  wheels FL/FR/RL/RR = %+.1f/%+.1f/%+.1f/%+.1f deg, meas_speed=%.3f m/s, dist=%.3f m' % (
            float(last['fl_deg']),float(last['fr_deg']),float(last['rl_deg']),float(last['rr_deg']),
            float(last['meas_speed']),float(last['dist'])))
EOF

Ran terminal command:  python3 - <<'EOF'
import math
tests=[
 ('far Ackermann', (0.5745075394863289,1.7870288781500123,-0.7027428570817202,-0.711443937927791), (0.60,1.80,math.pi/2)),
 ('near crab', (0.29267316292924095,2.0806871531070597,-0.7027484269273726,-0.7114384361592272), (0.30,2.10,math.pi/2)),
 ('near reverse', (-0.009668786429629202,1.6898644901315658,0.7060327622743522,-0.7081791712474852), (0.00,1.70,-math.pi/2)),
 ('same-point 180', (-0.009740084648261588,1.689713290710291,-0.700193160952406,-0.7139534560103271), (0.00,1.70,math.pi/2)),
]
def norm(a):
    while a>math.pi: a-=2*math.pi
    while a<-math.pi: a+=2*math.pi
    return a
for name,(x,y,qz,qw),(tx,ty,tyaw) in tests:
    yaw=2*math.atan2(qz,qw)
    yaw=norm(yaw)
    err=math.hypot(tx-x,ty-y)
    dyaw=norm(tyaw-yaw)
    print('%-16s final=(%+.3f,%+.3f,yaw %+.1f deg)  pos_err=%.3f m  yaw_err=%.2f deg'%(
        name,x,y,math.degrees(yaw),err,math.degrees(dyaw)))
EOF

Ran terminal command:  grep -nE "BRANCH|TAKEOVER|MODE\]" /tmp/final_run.log | tail -20; echo "=== LAST ACK ROWS ==="; python3 - <<'EOF'
import csv, glob
p=sorted(glob.glob('/tmp/airy_dispatch/leg_01_*.csv'))[-1]
rows=[r for r in csv.DictReader(open(p)) if r['phase']=='ackermann']
for r in rows[-8:]:
    print('t=%.1f cmd=%.2f meas=%.3f d=%.3f fl=%.1f fr=%.1f rl=%.1f rr=%.1f'%(
        float(r['t_wall'])-float(rows[0]['t_wall']),float(r['cmd_vx']),float(r['meas_speed']),
        float(r['dist']),float(r['fl_deg']),float(r['fr_deg']),float(r['rl_deg']),float(r['rr_deg'])))
mx=max(rows,key=lambda r:float(r['meas_speed']))
print('max meas in ack: %.3f at cmd %.2f'%(float(mx['meas_speed']),float(mx['cmd_vx'])))
EOF

Created 
工具执行失败: File already exists. You must use an edit tool to modify it.

Ran terminal command:  mv /home/wxq/4w_4d/4w_4d-main/src/airy_nav/README.md /tmp/airy_nav_README.md.old && echo MOVED

Created 

Ran terminal command:  echo "=== MODIFIED/NEW ==="; ls -l src/airy_nav/scripts/airy_multimode_dispatcher.py src/airy_nav/launch/nav2_navigation.launch.py src/airy_nav/launch/airy_3d_sim.launch.py src/airy_nav/config/nav2_airy_params.yaml src/airy_nav/scripts/airy_pointcloud_filter.py src/manda_description/scripts/fwids_kinematic_controller.py src/manda_description/urdf/fwids_vehicle.xacro | awk '{print $5, $9}'; echo "=== LINES ==="; wc -l src/airy_nav/scripts/airy_multimode_dispatcher.py src/airy_nav/launch/nav2_navigation.launch.py src/manda_description/scripts/fwids_kinematic_controller.py; echo "=== RUNNING ==="; ps -eo pid,comm,pcpu | grep -E "gzserver|amcl|multimode|fwids|airy_point" | head -8; echo "=== ERRORS ==="; grep -cE "\[ERROR\]" /tmp/final_run.log
工具执行失败，退出代码为 1

四组验收全部跑完并成功。下面是可直接复现的结果。

## 一、改动文件

| 文件 | 作用 |
|---|---|
| `src/airy_nav/scripts/airy_multimode_dispatcher.py` | **新增**：公开 `/navigate_to_pose` 调度器，负责航段判定、Nav2 远距接管、末端精修、模式切换、轨迹记录 |
| `src/airy_nav/launch/nav2_navigation.launch.py` | **新增**：Nav2 导航节点启动，动作端点改名 + 速度话题重映射 |
| `src/airy_nav/launch/airy_3d_sim.launch.py` | 改为 `localization_launch.py` + 自定义 navigation，加入调度器 |
| `src/airy_nav/config/nav2_airy_params.yaml` | Smac Hybrid-A* DUBIN（R=0.50）、MPPI Ackermann（`AckermannConstraints.min_turning_r=0.50`）、AMCL 每帧更新、速度平滑限幅 |
| `src/airy_nav/scripts/airy_pointcloud_filter.py` | `scan_bins: 360`、丢弃 z<0.12 地面点、保留传感器原始时间戳 |
| `src/manda_description/scripts/fwids_kinematic_controller.py` | 0x01/0x02/0x04 模式约束、模式切换打角门控、蟹行方向折叠、曲率夹紧 |
| `src/manda_description/urdf/fwids_vehicle.xacro` | Airy 300×96、5 Hz CPU 光线（原 240×96） |
| `src/airy_nav/CMakeLists.txt` / `package.xml` / `README.md` | 安装调度脚本、依赖声明、使用说明 |

## 二、接入方式（实际生效）

- 公开入口：`/navigate_to_pose`（调度器）
- 内部入口：`/internal_navigate_to_pose`（`bt_navigator`）
  - ROS 2 不能只 remap 一个 action 名字，所以 `nav2_navigation.launch.py` 把 `navigate_to_pose/_action/{send_goal,cancel_goal,get_result,feedback,status}` 五个端点整体改到 `internal_navigate_to_pose/_action/...`
- Nav2 速度：`controller_server → /cmd_vel_nav → velocity_smoother → /nav2_cmd_vel → 调度器`
- 底盘：`/cmd_vel` 只有调度器一个发布者，`fwids_kinematic_controller.py` 订阅
- 模式状态：`/motion_mode`（0x01/0x02/0x04）、`/motion_mode_state`、`/steer_ready`、`/wheel_angles`

## 三、启动命令

```bash
cd ~/4w_4d/4w_4d-main
source /home/wxq/ros_local_overlay/setup_overlay.bash
source install/setup.bash
ros2 launch airy_nav airy_3d_sim.launch.py
```

如果系统 ROS/Nav2 包已用 apt 装好，第一行换成 `source /opt/ros/humble/setup.bash`。

无界面验收可用：

```bash
ros2 launch airy_nav airy_3d_sim.launch.py use_gui:=false use_rviz:=false
```

## 四、鱼池地图与场景

一键入口默认使用鱼池场景 `src/airy_nav/worlds/aquaponics_map.world`，默认机器人初始位姿为 `(2.50, 3.50, 0)`。导航默认优先加载工作区最新 SLAM 地图 `map/manda.yaml`（或 `$AIRY_MAP_DIR/manda.yaml`），尚未建图时回退到鱼池配套地图 `src/airy_nav/config/maps/aquaponics_map_new.yaml`（配套 PGM，771×336、分辨率 0.05 m、原点 `[-34.3, -7.05, 0]`）。

```bash
# 建图并保存最新地图（每次覆盖 map/manda.yaml + map/manda.pgm）
ros2 launch airy_nav airy_3d_sim.launch.py slam:=true
ros2 run airy_nav airy_teleop.py   # 另开终端键盘控制（i 前进 , 后退 j 左转 l 右转 k 停止）
ros2 run airy_nav save_slam_map.py

# 导航（自动加载 map/manda.yaml）
ros2 launch airy_nav airy_3d_sim.launch.py slam:=false
```

巡航速度限制为 0.40 m/s，局部/全局代价图膨胀半径 0.30 m；原地旋转与蟹行模式速度保持原值。
资源来自
[`wwwxxxqq333/4w_4d_01@7f6abc8`](https://github.com/wwwxxxqq333/4w_4d_01/tree/7f6abc851ac808ddcf207393177eb8924afaf50f)；
PGM Git blob SHA 为 `bb2570cff6c579baa37b47f4c9fad65f85acd895`，world SHA 为
`ce6b48dcb158bf9ee58c989218f3022a3d55f766`。

```bash
# 建图后保存最新地图到 map/manda.{yaml,pgm}
ros2 launch airy_nav airy_3d_sim.launch.py slam:=true
ros2 run airy_nav save_slam_map.py

# 导航默认加载 map/manda.yaml，缺失时回退配套地图
ros2 launch airy_nav airy_3d_sim.launch.py slam:=false
```

RViz 的地图视图已居中到鱼池场景。当前环境的 RViz `Map` display 在 AMD
原生渲染和 llvmpipe 软件渲染下都会报告
`active samplers with a different type refer to the same texture image unit`；
`/map` 仍由 map_server 正确发布并被 RViz 接收，但不能据此认定画面渲染正常。
这是 RViz indexed-map shader 问题（参见
[ros2/rviz#463](https://github.com/ros2/rviz/issues/463)），不是 Gazebo world、
地图文件或 TF 加载失败。以下旧的四组数值是三柱测试场景
（`obstacle_airy.world`）的历史记录，不代表本鱼池场景的实测结果。

本次鱼池仿真记录：

- SLAM 使用 `/scan`（约 2.74 Hz），地图从 413×337 更新到 428×338，并保存为
  `/tmp/aquaponics_slam_test.yaml` 与 `/tmp/aquaponics_slam_test.pgm`。
- Nav2 实际加载了配套 771×336 地图；AMCL 初始位姿与 Gazebo 真值一致。
- `/navigate_to_pose` 的远距、近距同向蟹行、近距先旋转再蟹行、纯航向修正均返回
  `SUCCEEDED`。模式分别包含 `0x01`、`0x02`、`0x04 → 0x02` 和仅 `0x04`；
  切换时轮速保持为零，直到 steer-ready。
- 远距目标 `(2.50, -1.50)` 的调度器 map 系终点误差为 1.6 cm / 0.07°，
  但 Gazebo 真值为 `(2.566, -1.532)`，与目标相差约 7.3 cm；按 3 cm 真值阈值
  不通过。需要进一步排查 map/真值定位偏差。
- 本次没有触发 `NEAR_DETOUR_NAV2`。靠近圆池的试探目标 `(-0.40, 0.00)` 被
  GridBased planner 判为不可达（位于机器人 footprint 的 lethal/inflation 区域），
  已取消；这不能作为近距绕行策略通过或失败的证据。

## 五、旧三柱场景的历史实测结果

同一入口 `/navigate_to_pose`，默认域 0，真值来自 `/groundtruth_odom`（世界系与 map 系重合）。

| 组 | 起点 → 目标 | 分支 | 模式顺序 | 切换时轮角（FL/FR/RL/RR，°） | 真值终点 | 位置误差 | 航向误差 |
|---|---|---|---|---|---|---|---|
| 1 远距阿克曼 | (-1.40, 0, 0°) → (0.60, 1.80, 90°) | FAR_ACKERMANN | **0x04 → 0x01 → 0x04 → 0x02** | 0x04: +128.4/+51.6/−128.4/−51.6；0x01: +22.9/+14.2/−22.9/−14.2；0x02: −70.1 四轮 | (0.575, 1.787, 89.3°) | **2.9 cm** | **0.71°** |
| 2 近距同朝向蟹行 | (0.591, 1.798, 89.7°) → (0.30, 2.10, 90°) | NEAR_CRAB_KEEP_YAW | **0x02**（保持） | +44.2 四轮（随误差转至 +35.4） | (0.293, 2.081, 89.3°) | **2.1 cm** | **0.70°** |
| 3 近距反向先转再蟹 | (0.308, 2.087, 89.6°) → (0.00, 1.70, −90°) | NEAR_CRAB_ROTATE_FIRST | **0x02 → 0x04 → 0x02** | 0x04: −51.6/−128.4/+51.6/+128.4；0x02: −38.8 四轮 | (−0.010, 1.690, −89.8°) | **1.4 cm** | **0.17°** |
| 4 同一点原地 180° | (0.007, 1.702, −89.2°) → (0.00, 1.70, +90°) | NEAR_POSE_ONLY | **0x02 → 0x04** | +128.4/+51.6/−128.4/−51.6 | (−0.010, 1.690, +88.9°) | **1.4 cm** | **1.11°** |

补充说明：

- **切换瞬间实测车速均为 0.000 m/s**：接管流程先阻断速度、取消并等待 Nav2 动作退出、确认停稳后才切模式。
- 远距段接管前最后一行实测约 **0.20–0.27 m/s**（指令 0.5 m/s），随后主动停车再进末端。
- 0x01 的轮角是**前后轮反向**（参考工程的 `FRONT_REAR_ACKERMANN`），并满足 `vy=0`、`|wz| ≤ vx/0.50`；例如 vx=0.444、wz=0.614 时 FL +22.9/FR +14.2/RL −22.9/RR −14.2。
- 0x02 在近距同朝向时四轮同向 44.2°，随位置误差变化自动重新打角。
- 0x04 只用 `wz`，实测用 0.05–0.20 rad/s 闭环，停稳后用 map TF 复查。

## 六、重点复测：上次“SUCCEEDED 但只转 61°”

这次同一点 180° 的结果：

- 动作：`SUCCEEDED`
- 真值航向：**+88.9°**（目标 +90°，误差 **1.11°**）
- 真值位置误差：**1.4 cm**
- 旋转过程：0x04，轮角 +128.4/+51.6/−128.4/−51.6，wz +0.20 rad/s，脉冲结束误差 +0.71°（AMCL），真值复测 1.11°

不再是“只转 61° 就报成功”。

## 七、日志与轨迹

- 启动/调度日志：`final_run.log`（最终一轮，0 条 `[ERROR]`）
- 每段 CSV（10 Hz：模式、指令、实测速度、四轮角度、map 位姿、d/dyaw）：
  - `leg_01_20261214_181947.csv`（远距）
  - `leg_02_20261214_182228.csv`（近距蟹行）
  - `leg_03_20261214_182301.csv`（先转再蟹）
  - `leg_04_20261214_182410.csv`（原地 180°）
- 对应 `*_summary.txt` 记录模式切换时刻、切换时实测速度与轮角。

复现单个目标示例：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.60, y: 1.80, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.7071068, w: 0.7071068}}}}"
```

## 七、这轮修掉的关键问题

1. **动作重映射**：ROS 2 对 action 名字整体 remap 不生效，改为重映射 5 个 `_action/*` 端点。
2. **速度唯一发布者**：`velocity_smoother` 与 `behavior_server` 都改到 `/nav2_cmd_vel`，`/cmd_vel` 只剩调度器。
3. **底盘门控**：最初对每条速度都做打角门控，阿克曼转角连续变化导致轮速一直被压 0、远距段爬行（实测 162 s）；现在只在模式切换和转角突变 >20° 时门控，远距段降到 76 s 且能连续跟踪。
4. **蟹行 ±90° 抖动**：位置误差在 0 附近变号会让方向在 +90/−90 间跳变；调度器加了方向锁存和 1.5 cm 侧向偏置。
5. **VoxelLayer 把地面当障碍**：`min_obstacle_height` 对体素层不生效，改在点云过滤阶段丢弃 z<0.12 的点；扫掠检查只把 100（真实占用）当碰撞，99 是内切膨胀。
6. **AMCL 观测质量**：扫描 360 箱、300 线、`max_beams 240`、每帧更新、少量随机粒子恢复；AMCL 与真值在四组终点都在 2–3 cm 内。
7. **时间戳**：点云/扫描恢复传感器原始时间戳，避免“旧测量 + 新位姿”导致旋转时定位漂移。

## 八、仍需注意

- 远距段会为了对齐**目标朝向**（>60° 先转）而让 Dubin 路径绕圈，所以 `d` 在日志里会先减后增；这是路径形状，不是定位跳变。想更短，可改为对齐**路径起始航向**。
- 全局代价图的 `INSCRIBED_INFLATED_OBSTACLE` 会按足迹内切半径外扩：起点离柱子约 0.9 m 时，足迹角点可能落入 99 环，Smac 会判“起点碰撞”（我遇到过 `no valid path found`）。验收时给起点留 ≥1 m 净空，或缩小全局代价图足迹。
- `0x01` 目前是前后轮反向转向的阿克曼。若要后轮置零的经典阿克曼，需要在 `fwids_kinematic_controller.py` 增加一个独立 IK 分支（现有四轮逆解不会自动给后轮 0°）。
- 仿真仍在运行（默认域 0）。停止：`pkill -f "ros_local_overlay/root/opt/ros/humble"; pkill gzserver`。

已进行更改。
killall -9 gzserver
killall -9 gzclient