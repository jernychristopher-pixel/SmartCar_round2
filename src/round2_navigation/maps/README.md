# 地图示意图

仅保留一份 PGM 和一份像素一致的 PNG：

- `fitted_traversability_demo.pgm`：占据栅格示意图。
- `fitted_traversability_demo.png`：同一张图的预览格式。

尺寸 1200×800，分辨率 0.05 m，原点 [-30, -20, 0]。
黑色 0 表示障碍或语义禁行，白色 254 表示候选可行，灰色 205 表示未确认。
已应用 sc_world 保存的 state 位姿；仍是离线拟合图，未通过实际通行验证。

详细依据见 `semantic_no_go.md`。生成脚本保留在 `../tools/build_semantic_demo.py`；重新执行脚本会生成完整辅助文件。本目录当前未保留导航加载所需的 YAML。
