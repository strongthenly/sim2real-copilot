---
id: GAP-候选-2026-12-04-b
title: 多机林区融合地图的 RViz 地面/树冠遮挡清理与远场冠层伪地面抑制（M2）
layer: L6 / L8 / L10
status: 候选
report_level: 离线通过
scope:
  airframe: fouruav (3-UAV sim)
  firmware: AirSim SimpleFlight (UE4.27) + WSL ROS1 Noetic (swarm_bridge M2)
  sensors: [TwinLidarPreview (-7~52 deg)]
  config: [~/swarm_ws/src/swarm_bridge/rviz/swarm_3uav.rviz, swarm_forest_core.py, swarm_global_mapper.py]
evidence:
  real: []
  sim:
    - real_pcd_offline: global_map_20261204_174051.pcd（290,660 体素中地面+树冠占 95.7%，仅保留巡检 ROI 树干带 AGL 0.8~3.2 m 后降至 12,511 体素 = 4.3%，检出 35 棵松树，平均覆盖率 79.3%，ground_z=[-1.43, 1.43] m）
    - synthetic_calibration: test_offline.py（手算真值校准：互补双机 100% vs 单机 50% -> synergy=+50%，低矮灌木 0 误检，地下 -3m 噪点免疫）
  source:
    - knowledge/domains/KB_forest.md
    - knowledge/gap-ledger/GAP-0001-mid360-vertical-fov.md
verified_at: 2026-12-04
revalidate_on: [更换林区关卡, 修改体素分辨率或 ROI 范围, 实机回放验证]
---

## 差异 / 实测问题
1. **多机 RViz 点云杂乱根因**：同时显示 3 路原始 `/uav1..3/lidar` 与全高 `/swarm/global_map` 时，林区地面（`z≈-1.0~0.0 m`，占 ~45%）与树冠（`z>3.0 m`，占 ~35%+）叠加导致画面糊成一片，掩盖树干与无人机。
2. **远场冠层伪地面与山地大高差**：MID-360 垂直视场下沿为 `-7°`（见 GAP-0001），远场只打到树冠；同时松树林 v5 全图（230 棵树，ROS `world` 有效林区 `X∈[-80, 50] m, Y∈[-35, 80] m`，约 `130 m × 115 m`）存在 **`-9.6 m ~ +52.3 m` 的山地坡度高差**（`dz/dx ≈ -0.054, dz/dy ≈ +0.066`）。固定绝对高度或全局平坦地面截断会在全图巡检时直接撞山坡或压扁高坡树干地面高程。

## 补偿方式
- **坡面稳健地面估计**：`estimate_ground_grid` 使用局域 5×5 邻域 35% 分位做局部坡面一致性过滤（保留真实山地坡度、滤除局部冠层跳变）；`VoxelFusionMap` 垂向范围放开至 `z∈[-25, 70] m`，ROI 放开至 `±115 m`。
- **实时 LiDAR 仿地飞行（Terrain-Following AGL）**：`estimate_local_ground_from_lidars` 用三机下方 `8.5 m` 半径内 `35%` 分位估计局部地面（坡面离线跟踪误差仅 `0.24 m`，消除 `10%` 分位的下坡偏低偏差），动态维持恒定离地高度 `AGL=2.6 m` 与相对地面高度护栏 `[gnd+1.2, gnd+6.5] m`。
- **全图蛇形巡检 + 清爽 RViz**：`swarm_safe_controller.py` 默认 `fullmap` 模式按 `18 m` 航线间距生成 18 航点蛇形全图航线（RViz 叠加黄色边界框 + 青色规划航线 + 实时进度/ETA）；RViz 默认仅显示**纯树干带点云 `/swarm/trunk_cloud`（4.3% 点数）** + **绿/橙/红树干覆盖柱 `/swarm/tree_markers`** + 3 机航迹与避障力。

## 对 agent 的影响
做林区多机可视化或在线树干检测时，必须将“全高存储点云”与“RViz 树干带显示点云”分离，并先跑合成真值校准测试再解读真实点云覆盖率。
