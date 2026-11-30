# 二轮参赛工作空间

本工作空间位于 `/home/jerry/SmartCar/22round2-solution`，基于 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。
这是开发骨架，尚未实现完整比赛。题目文档位于相邻的 `22round2/docs/`。

## 目录与职责

| 包 | 当前内容 | 后续工作 |
|---|---|---|
| `smart_car_description` | 链接题目原始 Humble 包，包含车辆、传感器、场地与行人 | 保留上游原样；题目几何布局不能修改 |
| `round2_navigation` | Twist→TwistStamped 适配、超时清零与曲率限幅 | 地图、AMCL/Nav2 配置、窄门导航、倒车恢复 |
| `round2_perception` | 相机、相机内参和雷达的接收状态监控 | 检测、OCR、视觉障碍定位、交通标志 |
| `round2_mission` | 等待/校验订单、发布自身状态 | 九任务调度、分支、签收与失败恢复 |
| `round2_bringup` | 将平台与参赛节点统一启动 | 后续接入地图定位和视觉推理 |

节点只报告真实接收状态。骨架不会自动驾驶，不生成识别结果，也不模拟裁判签收成功。

## 构建

```bash
cd /home/jerry/SmartCar/22round2-solution
bash scripts/build.sh
```

脚本采用单任务构建与低进程优先级。它读取系统 Humble，并在存在时沿用一轮已修复的 TF2 overlay，不修改系统 ROS。
当前骨架使用系统 Python 3.10；视觉开发环境在相邻 `22round2-learning`，后续接入推理节点时应明确解释器与依赖，不假设激活 venv 就会改变已生成 ROS 可执行文件的 shebang。

## 启动

只启动三个骨架节点，不开仿真：

```bash
source /home/jerry/SmartCar/22round2-solution/scripts/env.bash
ros2 launch round2_bringup bringup.launch.py simulation:=false use_sim_time:=false
```

启动题目仿真与骨架节点（默认无 GUI）：

```bash
bash /home/jerry/SmartCar/22round2-solution/scripts/start_sim.sh
```

需要 Gazebo 窗口时加 `gui:=true`。同一时刻只运行一套仿真；运行前先退出旧的一轮仿真，或给新终端指定不同的 ROS_DOMAIN_ID 和 GAZEBO_MASTER_URI。
停止使用 Ctrl+C。此命令尚不会加载 AMCL/Nav2 或开始配送。

## 接口约定

```text
未来 Nav2 / 遥控（明确选择其一）
    → /round2/cmd_vel  [Twist]
    → cmd_vel_adapter
    → /cmd_vel         [TwistStamped，题目 Humble 底盘]

/scan + /camera/image_raw + /camera/camera_info → sensor_monitor
/order/parsed [String JSON] → mission_manager
```

适配器不能替代雷达碰撞检查、底盘看门狗或独立急停。目前没有多来源速度仲裁；不得让其他节点绕过适配器同时发布 `/cmd_vel`。
上游轮序、超时参数与控制器版本是否匹配，仍需后续在单独仿真中实测并向考核方确认允许的适配方式。初始化不修改这些参数。

## 待实现清单

1. 底盘直行/转弯/停止与传感器联调，确认平台接口。
2. 建图与合法道路禁行约束；当前没有提供占据栅格地图。
3. AMCL、Hybrid A*、局部控制与多目标导航。
4. 安全倒车、封路记忆和重新规划。
5. 货物检测、OCR与订单模型；模型不随骨架伪造。
6. 错单分支、停稳验收、调用测评端 `/cargo/deliver`、返航和计时。

`upstream.json` 记录题目版本。`src/smart_car_description` 是链接，编辑其中内容会改到题目仓库；参赛逻辑写在自己的四个包中。
