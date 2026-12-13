# 地图目录（2026-12-13 整理后）

统一命名约定：每个地图目录都有 `campus.pgm` + `campus.yaml`。

- `campus.pgm`：**占据栅格图**（P5 格式，1200×800，0.05 m/格，场地坐标系，原点 `[-30, -20]`）
  - `0` = 占据（障碍）、`254` = 自由（可通行）、`205` = 未知
- `campus.yaml`：地图元数据（`resolution: 0.05`、`origin: [-30,-20,0]`、trinary 阈值）

`maps/submission/campus.pgm` 就是 **P1 要提交的那张图**（官方平面图先验 + 语义可通行区，覆盖率 100%、障碍 IoU 0.84@0.1 m）。

```
maps/
├── submission/                  # ★ P1 最终提交物（campus.pgm + yaml）
├── recordings/                  # 原始激光+里程计录制（离线建图输入）
│   ├── scans_clean3.npz         #   35,706 帧，干净驾驶 2 圈外环（主力数据）
│   ├── scans_gap1.npz           #    6,302 帧，补扫路线
│   └── scans_nw1.npz            #    4,990 帧，最新一次（西北/中央补扫，2026-12-12）
├── runs/                        # 精选后的地图产物（每个目录一次建图结果）
│   ├── clean-two-laps-offline/  #   纯激光最佳：scans_clean3 离线图，覆盖 59.7%
│   ├── explorer-online/         #   在线探索最佳：覆盖率 86.2%（纯激光）
│   ├── latest-run-offline/      #   最新跑车图：scans_nw1，仅西北块，覆盖 7.8%
│   ├── clean-lap-online/        #   在线 dense 外环 1 圈，覆盖 48.4%
│   └── short-clean-precision/   #   33 m 短程高精度图（precision 0.70@0.3 m，覆盖小）
├── routes/                      # 规划/回归航线 CSV（P1 地图不依赖它们）
├── gt_obstacles.npy             # 离线评测用真值障碍栅格（来自 world 碰撞几何）
└── README.md
```

## 已删除/合并的历史目录（原 `maps/runs/`）

为免混乱，旧的实验产物已清理：`20261207-*`、`20261210-*`、`20261211-*`、`dense-*`、
`offline-test*`/`offline-odom*`/`offline-v2`/`offline-global`/`offline-clean2`/`offline-clean3b`、
`p1-run`/`p1-run3`/`p1-run4`、以及早期 `scans_*.npz` 录制。需要复现时用
`tools/experiments/offline_mapper.py` 从 `recordings/` 重新生成即可。

旧文件到新名字的对应：

| 旧路径 | 新路径 |
|---|---|
| `maps/runs/offline-clean3d` | `maps/runs/clean-two-laps-offline` |
| `maps/runs/p1-run2` | `maps/runs/explorer-online` |
| `maps/runs/offline-nw1` | `maps/runs/latest-run-offline` |
| `maps/runs/p1-clean5` | `maps/runs/clean-lap-online` |
| `maps/runs/offline-clean` | `maps/runs/short-clean-precision` |
| `maps/runs/scans_clean3.npz` 等 | `maps/recordings/` |

## 复现命令

```bash
# 从录制重新出图（离线 scan-to-map）
python3 tools/experiments/offline_mapper.py \
  --npz maps/recordings/scans_clean3.npz \
  --out maps/runs/rebuilt-check --keyframe 12 --iterations 2 --mode global

# 重新生成 P1 提交图
python3 tools/experiments/build_plan_map.py --out maps/submission

# 统一评测（submission + runs 全部地图）
python3 tools/experiments/check_p1_map.py
```

评测结果写入 `docs/p1_map_check_runs.json`；P1 官方口径记录在 `docs/p1_map_check_current.json`。
