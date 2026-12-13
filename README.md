# 二轮参赛工作空间

本工作空间位于 `/home/jerry/SmartCar/22round2-solution`，基于 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。题目文档在相邻的 `22round2/docs/`，视觉依赖在 `22round2-learning/`，建图实验工具在 `22round2-lab/`。

这是参赛工程骨架，尚未实现完整比赛。节点只报告真实接收状态，不自动驾驶、不生成识别结果、不模拟签收。

## 目录结构

```text
22round2-solution/
├── src/
│   ├── round2_bringup/        统一启动、底盘/传感器/节点编排
│   ├── round2_navigation/     激光建图、地图保存、速度适配、URDF 补丁
│   ├── round2_perception/     相机/雷达接收状态监控（识别待实现）
│   ├── round2_mission/        订单校验与任务骨架（调度待实现）
│   └── smart_car_description -> 题目原始 Humble 包（只读）
├── scripts/
│   ├── build.sh               单任务、低优先级构建
│   ├── env.bash               ROS 环境 + 本机 Fast DDS 覆盖
│   ├── start_sim.sh           启动题目仿真与骨架节点
│   └── save_map.sh            把当前 /map 存成 PGM/YAML
├── config/fastdds_udp.xml     沙箱内强制 UDP 的 Fast DDS 配置
├── maps/
│   ├── runs/                  实测地图（每个会话一个目录）
│   ├── routes/                任务 6 楼内路线验证（CSV/PNG/说明）
│   └── （语义先验在 src/round2_navigation/maps/）
├── docs/
│   └── mapping.md             建图实验、覆盖率、门洞与 A/B 栋结论
├── build/ install/            colcon 产物（未纳入版本控制）
├── upstream.json              题目版本记录
└── README.md
```

仓库外的实验工具与原始数据放在 `/home/jerry/SmartCar/22round2-lab/`：探索/回归脚本、路线文件、覆盖率统计与中间图，不参与比赛运行。交付地图在 `maps/`（结构见 `maps/README.md`；P1 提交图在 `maps/submission/`）。

| 包 | 当前内容 | 后续工作 |
|---|---|---|
| `smart_car_description` | 链接题目原始包，含车辆、传感器、场地与行人 | 保留上游原样；几何布局不能修改 |
| `round2_navigation` | 实时激光建图、地图保存、Twist→TwistStamped 适配 | AMCL/Nav2 配置、窄门导航、倒车恢复 |
| `round2_perception` | 相机、内参和雷达的接收状态监控 | 检测、OCR、视觉障碍定位、交通标志 |
| `round2_mission` | 等待/校验订单、发布自身状态 | 九任务调度、分支、签收与失败恢复 |
| `round2_bringup` | 将平台与参赛节点统一启动 | 接入地图定位和视觉推理 |

## 构建

```bash
cd /home/jerry/SmartCar/22round2-solution
bash scripts/build.sh
```

脚本采用单任务构建与低进程优先级。它读取系统 Humble，并在存在时沿用一轮已修复的 TF2 overlay，不修改系统 ROS。当前骨架使用系统 Python 3.10；视觉环境在 `22round2-learning`，接入推理节点时要明确解释器与依赖，不能假设激活 venv 会改变已生成 ROS 可执行文件的 shebang。

修改 `src/` 下的配置后需要重新 `colcon build`，正常启动读取的是 `install/` 下的副本。

## 启动

只启动骨架节点，不开仿真：

```bash
source /home/jerry/SmartCar/22round2-solution/scripts/env.bash
ros2 launch round2_bringup bringup.launch.py simulation:=false use_sim_time:=false
```

启动题目仿真与骨架节点（默认无 GUI）：

```bash
bash /home/jerry/SmartCar/22round2-solution/scripts/start_sim.sh
```

需要 Gazebo 窗口时加 `gui:=true`。同一时刻只运行一套仿真；运行前先退出旧仿真，或给新终端指定不同的 `ROS_DOMAIN_ID` 和 `GAZEBO_MASTER_URI`。停止用 Ctrl+C。此命令尚不会加载 AMCL/Nav2 或开始配送。

## 激光建图

在工作区根目录启动仿真后，另开终端：

```bash
source scripts/env.bash
ros2 launch round2_navigation mapping.launch.py rviz:=true
```

已有 Gazebo 时直接接入；省资源用 `rviz:=false`。遥控驾驶（建图演练允许，正式比赛禁止人工接管）：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/round2/cmd_vel -p speed:=0.20 -p turn:=0.32
```

停车后保持建图运行，执行 `bash scripts/save_map.sh`，结果写入 `maps/runs/<时间戳>/campus.{pgm,yaml}`（整理后的精选目录见 `maps/README.md`）。保存成功只代表收到栅格；覆盖率、回环和窄门轮廓要另行检查。

建图输入 `/scan` 与 `odom → base_footprint → lidar_link`，输出 `/map` 和 `map → odom`，分辨率 0.05 m。图像是雷达扫描高度的占据观测：行人会留下痕迹，地面低物和草地需要额外的感知与标注。

已完成的实测会话（详细过程、覆盖率与问题记录见 [docs/mapping.md](docs/mapping.md)）：

| 会话 | 路线 | 地图自由区 | 说明 |
|---|---|---:|---|
| `20261207-loop` | 绕南侧建筑 54.8 m | 204.9 m² | 定路线回归，发现低矮道具与转弯里程计问题 |
| `20261207-explore` | 两轮自主探索共 154.7 m | 429.8 m² | 环路、仓库内部；单轮覆盖约 1/3 |
| `20261207-door-test` | 门洞感知探索 60.9 m | 248.1 m² | 规划半径降到 0.12 m 后进入 A/C 一带 |

任务 6 的 C 南门 → B 送达点 → A 南门楼内路线已做离线通行性验证（68.0 m，最窄净距 0.14 m），见 [maps/routes/README.md](maps/routes/README.md)。

## 接口约定

```text
未来 Nav2 / 遥控（明确选择其一）
    → /round2/cmd_vel  [Twist]
    → cmd_vel_adapter
    → /cmd_vel         [TwistStamped，题目 Humble 底盘]

/scan + /camera/image_raw + /camera/camera_info → sensor_monitor
/order/parsed [String JSON] → mission_manager
```

适配器不能替代雷达碰撞检查、底盘看门狗或独立急停。目前没有多来源速度仲裁；不得让其他节点绕过适配器同时发布 `/cmd_vel`。上游轮序、超时参数与控制器版本是否匹配，仍需在单独仿真中实测并向考核方确认允许的适配方式；初始化不修改这些参数。

## 待实现清单

1. 底盘直行/转弯/停止与传感器联调，确认平台接口。
2. 完成全场实扫，验证回环与覆盖率，把语义禁行约束与地图对齐。
3. AMCL、Hybrid A*、局部控制与多目标导航。
4. 安全倒车、封路记忆和重新规划。
5. 货物检测、OCR 与订单模型；模型不随骨架伪造。
6. 错单分支、停稳验收、调用测评端 `/cargo/deliver`、返航和计时。

`upstream.json` 记录题目版本。`src/smart_car_description` 是符号链接，编辑其内容会改到题目仓库；参赛逻辑写在自己的四个包中。
