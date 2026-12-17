# 建图（自动打开 Gazebo 界面 + 建图配置好的 RViz，无需手动启动）
cd /home/wxq/4w_4d/4w_4d-main
source /home/wxq/ros_local_overlay/setup_overlay.bash
source install/setup.bash
ros2 launch airy_nav airy_3d_sim.launch.py slam:=true

# RViz 视口仍然全黑/闪烁时，用纯软件渲染做对照（只影响 RViz）
# ros2 launch airy_nav airy_3d_sim.launch.py slam:=true rviz_renderer:=software

# 键盘控制（另开终端；i 前进  , 后退  j 左转  l 右转  k 停止）
cd /home/wxq/4w_4d/4w_4d-main
source /home/wxq/ros_local_overlay/setup_overlay.bash
source install/setup.bash
ros2 run airy_nav airy_teleop.py

# 建图完成后保存（覆盖 map/manda.yaml + map/manda.pgm）
cd /home/wxq/4w_4d/4w_4d-main
source /home/wxq/ros_local_overlay/setup_overlay.bash
source install/setup.bash
ros2 run airy_nav save_slam_map.py

# 导航（另开终端；自动打开 Gazebo 界面 + 导航配置好的 RViz，初始位姿自动设为出生位置）
cd /home/wxq/4w_4d/4w_4d-main
source /home/wxq/ros_local_overlay/setup_overlay.bash
source install/setup.bash
ros2 launch airy_nav airy_3d_sim.launch.py
