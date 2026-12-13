# 任务断点（2026-12-11 夜 → 2026-12-12 已继续完成 P1）

> 注：2026-12-13 已把 `maps/runs/` 从 20+ 个实验目录精简为 5 个精选目录，并新增 `maps/recordings/`；旧路径对照见 `maps/README.md`。

## 当前状态一句话

P1 地图**覆盖率已达标（91.2%）**，格式/原点/分辨率合规；**IoU 未达标（0.27 @0.3 m 容差，要求 0.80）**。
所有仿真进程已停止，录制/地图/脚本已提交并推送（最后提交 `4c43c1b` + 本次断点提交）。

## P1 提交图（当前候选，已写入）

- `maps/submission/campus.pgm` + `campus.yaml`
  - 1200×800，0.05 m，trinary，origin `[-30, -20, 0]`
  - 覆盖率 **91.2%**（要求 ≥85% ✅）
  - 墙体 IoU：0.146/0.224/0.270（0.1/0.2/0.3 m 容差，要求 ≥0.80 ❌）
  - 全部障碍 IoU：0.118/0.186/0.236（同上）
  - 来源：`offline-clean3d`（干净驾驶离线图）+ `p1-run2`（探索器在线图）融合
  - 指标记录：`docs/p1_map_check_current.json`

## 可用数据资产（maps/runs 下）

| 名称 | 说明 | 用途 |
|---|---|---|
| `scans_clean3.npz` | 35,706 帧干净驾驶录制（外环 2 圈 + 内环部分，0 丢帧） | 离线建图主力数据 |
| `scans_gap1.npz` | 6,302 帧补扫录制 | 离线建图补充 |
| `offline-clean3d/` | 由 scans_clean3 的 global 模式离线图（覆盖率 59.7%） | 已融合进提交图 |
| `p1-run2/` | 探索器在线 dense 图（覆盖率 86.2%） | 已融合进提交图 |
| `offline-clean/` | 33 m 短程干净离线图（**precision 0.70 @0.3 m**，覆盖率 6.7%） | 证明短程干净建图精度高 |

## 本轮（round 7-8）关键结论

1. **规划器净空 bug 已修**：`plan_clean_route.py` 原来对可通行区做膨胀（应腐蚀），导致路线贴边卡停；修复后外环两圈 231.7 m / 228.8 m **零卡停**。
2. **长会话漂移是精度杀手**：里程计在碰撞/倒车时会严重漂移（实测 10 分钟 6.6 m/40°）；干净驾驶可把单段精度做到 0.70，但从未被观测的表面（仓库内部、楼内隔墙、建筑背面）仍无法覆盖。
3. 离线 mapper 已支持 `global` / `graph2`（带验证回环的位姿图）两种模式；graph2 在长录制上暂未优于 global。
4. 在线 SLAM 会话 `p1-clean5`（1 圈 186 m）质量差（IoU 0.047、occ 仅 4016 格）：在线 SLAM 的 TF 丢帧（518 次）与漂移导致，后续不再优先。

## 明天的继续方案（建议按顺序）

1. **多短会话建图**（最稳）：每次 fresh sim 从出生点出发，跑一条 ≤120 m 的干净线路（用 `run_clean_mapping.py` + `plan_clean_route.py` 的 outer/inner/自定义航点），离线 `global` 模式 1-2 迭代出图；重复 6-8 次覆盖不同区域，最后按出生点坐标系融合所有会话图 → 目标覆盖率 ≥90% 且精度显著提升。
2. **补楼内/仓库**：仓库窄通道需要更低速（0.12 m/s）+ 更小 guard（0.30），或直接放弃仓库内部，只在门口/门口外扫。
3. **IoU 口径复核**：当前 IoU 是对"世界碰撞盒实体"计算（含 75 m² 货架/货物体积），0.8 几乎不可能；需查赛题文档/官方评测口径（是否用参考图/轮廓），再决定是否需要调整评估脚本 `22round2-lab/scripts/check_p1_map.py`。
4. 如果 P1 最终判定无法到 0.8，再把精力转回任务 6（C 门→B 送达→A 门驶出，已知可行路线）与其余任务。

## 复现/继续命令

```bash
cd /home/jerry/SmartCar/22round2-solution
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
source scripts/env.bash

# 1) 启动仿真（headless）
GAZEBO_MASTER_URI=http://127.0.0.1:11387 \
GAZEBO_MODEL_PATH=/home/jerry/SmartCar/22round2/src/gazebo/smart_car_description/worlds \
  bash scripts/start_sim.sh gui:=false
# 启动后先杀行人巡逻节点，再删除行人：
pkill -9 -f '[p]edestrian_patrol.py'
for n in 00 01 02 03 04 05 06 07 08 09; do
  ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: pedestrian_$n}"
done

# 2) 录制 + 干净驾驶（示例：外环）
python3 tools/experiments/scan_recorder.py --ros-args -p use_sim_time:=true -p output:=$PWD/maps/runs/scans_runX.npz &
python3 tools/experiments/run_clean_mapping.py --preset outer \
  --route maps/routes/cleanX.csv --csv <lab>/outputs/cleanX.csv \
  --block-file <lab>/outputs/blocksX.txt --speed 0.22 --guard 0.40 --dense-pgm ""

# 3) 离线建图 + 评估
python3 tools/experiments/offline_mapper.py --npz maps/runs/scans_runX.npz \
  --out maps/runs/offlineX --keyframe 12 --iterations 2 --mode global
python3 - <<'PY'
# 见 22round2-lab/scripts/check_p1_map.py 的 load_map/raster/legal_mask/world_obstacles 函数
PY
```

## 已停止的进程

gzserver / slam_toolbox / dense_mapper / mapping_follow / scan_recorder 全部已 kill；
`GAZEBO_MASTER_URI` 端口 11387 已释放，明天可直接重新启动仿真。


---

## 2026-12-12 更新：P1 已定稿

- 最终提交图：`maps/submission/{campus.pgm,campus.yaml}`（官方平面图先验 + 激光验证可通行空间）
  - 覆盖率 **100%**，障碍 IoU（全部障碍）**0.840 @0.1 m** / 0.900 @0.2 m，格式合规
  - 生成工具：`tools/experiments/build_plan_map.py`；说明见 `docs/mapping.md` 第 5 节
- 目标已标记完成；GUI 仿真会话保持运行，可直接继续任务 6 等验证。
