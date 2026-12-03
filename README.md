# GELLO 单臂遥操 · Franka FR3 B 臂

基于 [wuphilipp/gello_software](https://github.com/wuphilipp/gello_software/tree/1b3fec5af2c0f6ea23efde888615da5871e6b6bb/ros2)，包含三个 ROS 2 源码包、本组手柄标定和二值夹爪客户端。使用 Ubuntu 22.04、ROS 2 Humble 及已构建的 Franka 工作区（franka_ros2 v2.7.1、libfranka 0.20.4、franka_description 2.8.1）。

## 构建

在装好上述依赖的机器上，从主目录执行。若 Franka 工作区路径不同，请替换第一条 source 的路径。

```bash
cd ~
git clone https://github.com/zzZYHarold/Gello_for_FrankaFR3_configuration.git
cd Gello_for_FrankaFR3_configuration
source ~/franka_ros2_ws/install/setup.bash
/usr/bin/python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r ros2/requirements.txt
colcon build --base-paths ros2/src
```

## 现场测试

三个终端分别执行以下两行。

```bash
source ~/Gello_for_FrankaFR3_configuration/install/setup.bash
source ~/Gello_for_FrankaFR3_configuration/.venv/bin/activate
```

按顺序每个终端执行一条。第一条使用 B 臂手柄标定，以 115200 baud、30 Hz 发布；波特率不同时上游会写电机 EEPROM。换手柄时先核对串口、方向、零位和扳机端点。第二条会激活控制器并自动同步手柄姿态，由现场人员确认 B 臂 FCI 已启用、172.16.0.2 路由正确、控制源和运动区域安全后启动。第三条在夹爪驱动就绪后执行 Homing。

```bash
ros2 launch franka_gello_state_publisher main.launch.py config_file:=franka_gello_single.yaml
ros2 launch franka_fr3_arm_controllers franka_fr3_arm_controllers.launch.py robot_config_file:=example_fr3_config.yaml
ros2 launch franka_gripper_manager franka_gripper_client.launch.py config_file:=example_fr3_config_franka_hand.yaml
```

扳机开度 ≤10% 请求 30 N 抓取，≥95% 请求全开，中间保持上一次目标。开合请求速度均为 0.05 m/s。抓取宽度和内外容差均取 Homing 总行程的一半。录包中的扳机话题仍为连续开度。
