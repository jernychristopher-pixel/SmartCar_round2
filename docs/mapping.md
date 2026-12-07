# 建图实验记录

本文记录 2026-12-07 的建图验证：定路线回归、自主探索、门洞与 A/B 栋核查。实验脚本与中间数据在仓库外的 `22round2-lab/`，交付地图在 `maps/runs/`。

建图链路：`slam_toolbox`（异步建图）← `/scan` + `odom → base_footprint`，输出 `/map` 和 `map → odom`；`scripts/save_map.sh` 用 `nav2_map_server map_saver_cli` 存 5 cm 的 PGM/YAML。语义先验在 `src/round2_navigation/maps/fitted_traversability_demo.pgm`（白色候选可行、黑色禁行/碰撞、灰色未确认）。

## 1. 定路线回归

工具：`22round2-lab/scripts/mapping_drive.sh`、`mapping_loop.sh`；路线由运行时 link 位姿和碰撞盒生成（`link_states_survey.sh`），不是手估坐标。为把车压在离线路线上，跟踪用了 Gazebo 真值（`mapping_follow.py --truth`），**只用于回归，比赛行驶必须使用 AMCL 等定位**。

| 项目 | 结果 |
|---|---|
| 路线 | 绕南侧建筑一圈，真值约 54.8 m（中途倒车 0.72 m 脱困） |
| 地图 | 567×370 格，0.05 m/格，覆盖 28.4×18.5 m |
| 自由区 | 204.9 m²（出发时 2.0 m²） |
| 墙体 | 6.91 m² |

![回归地图](../maps/runs/20261207-loop/preview.png)

暴露的问题：

1. **低矮路面道具雷达看不到。** 车在 `(10.2, -16.95)` 被 7 cm 高的 `road_hazard` 顶住，倒车 0.7 m 才脱困；路线必须按已知道具位置避让，正式建图要由视觉/语义层补上低物。
2. **连续转弯的里程计误差会累积。** 直线标定（`odom_check.py`）里程计/真值比例 0.995（1.435 m 对 1.442 m），但绕场一圈回到起点后 `/odom` 与真值相差数米，地图南墙出现重影。下一步应降低转弯速度、核对轮胎摩擦并调整回环检测。

## 2. 自主探索

工具：`22round2-lab/scripts/explore_mapping.py`。在语义合法区内实时标记已观测格，每次选最近的可达未观测格，A* 规划 + 纯跟踪；障碍前倒车重规划，卡死或反复受阻放弃该角落。语义掩膜与真实位置的对齐用 Gazebo 真值完成，**交付地图仍全部来自 `slam_toolbox`**；比赛行驶不得使用真值。

| 项目 | 第 1 轮 | 第 2 轮 |
|---|---:|---:|
| 行驶距离 | 91.4 m | 63.3 m |
| 可达合法区覆盖率 | 33.9%（253.7 m² / 747.6 m²） | 33.4%（250.1 m² / 747.6 m²） |
| 主要区域 | 南环、东侧、北侧 | 西环、仓库内部 |

两轮合并的 SLAM 地图 767×723 格、38.4×36.1 m，自由区 **429.8 m²**、墙体 13.23 m²；仓库货架、环路与南侧建筑成形。

![探索路线](/home/jerry/SmartCar/22round2-lab/outputs/mapping-explore/explore_overview.png)

![探索地图](../maps/runs/20261207-explore/preview.png)

单轮覆盖率只有约三分之一，完整全场需要多轮或更长的会话；探索器支持 `--resume <上次csv>` 复用已观测掩膜。

## 3. 门洞与 A/B 栋

A 栋此前被判“到不了”，原因是**规划膨胀吃掉了 0.9 m 门洞**：语义图上的门洞只剩约 0.5 m，按 0.18 m 半径膨胀后不足 0.36 m。把探索节点的规划半径降到 **0.12 m**（安全距离仍由激光守卫负责）后，从出生点出发的可达区由 **747.6 m²** 增至 **877.6 m²**：

| 目标 | 0.12 m | 0.18 m |
|---|---|---|
| A 栋内部 `(20,14)` | 可达，路径 51.6 m | 不可达 |
| C 栋内部 `(15,3)` | 可达，33.5 m | 可达，33.9 m |
| 码头 `(24.5,16)` | 可达，55.8 m | 可达，55.8 m |
| 仓库 `(-12,-9)` | 可达，7.7 m | 可达，7.7 m |
| B 栋内部 `(8,-13)` | **不可达** | 不可达 |

完整验证输出：`/home/jerry/SmartCar/22round2-lab/outputs/mapping-explore/door_check.txt`。降低半径后的 12 分钟探索首次进入 A/C 一带，地图里能看到房间轮廓：

![门洞试验地图](../maps/runs/20261207-door-test/preview.png)

该会话的合法区覆盖率（绿=已观测，橙=未观测；A 栋房间已被扫到）：

![门洞会话覆盖率](/home/jerry/SmartCar/22round2-lab/outputs/mapping-explore/door2_coverage.png)

该会话地图单独保存，未与第 2 节主图合并。

**B 栋仍进不去。** 0.08–0.18 m 各档膨胀下 B 栋内部始终是独立连通域；`map.world` 的碰撞几何在 B 栋四周没有 0.9 m 的地面缺口，只有北侧门厅一带可达。除非赛方确认 B 栋另有入口，或允许改 world，否则 B 栋内部无法建图。A 栋内部还有独立房间，当前掩膜只覆盖入口附近。

**失败路线记录**：`build_plan_mask.py` 尝试用运行时碰撞盒直接生成规划栅格，但 `link_states` 缺少部分 `sc_world` 墙体，生成的图会让车穿墙、反复卡死，已弃用；语义掩膜仍是更可靠的墙体来源。

## 4. 工具与数据位置

| 内容 | 位置 |
|---|---|
| 回归/探索/门洞脚本 | `/home/jerry/SmartCar/22round2-lab/scripts/` |
| 路线、覆盖率、门洞验证、中间图 | `/home/jerry/SmartCar/22round2-lab/outputs/` |
| 交付地图（PGM/YAML/预览） | `maps/runs/<会话>/` |
| 建图启动、保存脚本 | `scripts/`（本仓库） |
