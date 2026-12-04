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
2. **远场冠层伪地面**：MID-360 垂直视场下沿为 `-7°`（见 GAP-0001），距机 25~30 m 处射线打不到地面只打到树冠；若地面基准取全场中位数，远场树冠格（`gz=+5~+6.7 m`）会通过 3×3 邻域自洽检查并误判成地面。

## 补偿方式
- **地面估计稳健化**：`estimate_ground_grid` 改用全场低分位（20% 分位）作为地面基准线，拦截远场冠层伪地面格；配合巡检 ROI 限制统计与显示范围。
- **RViz 清爽分层**：默认关闭 3 路原始 LiDAR、TF 轴箭头与全高 3D 地图（保留在左侧面板可随时勾选），默认仅显示 **树干带纯点云 `/swarm/trunk_cloud`（仅占总点数 4.3%）** + **绿/橙/红语义树干覆盖柱 `/swarm/tree_markers`（含 `T05 92% (+25%)` 协同增益标签）** + 3 机航迹与避障力箭头。
- **三机双向巡检**：`swarm_safe_controller.py` 新增 `patrol` 双向折返巡检模式（去程 + 横移 + 回程），从前后两侧配合三机多视角闭合树干 `(θ,z)` 覆盖率，并基于 M1 实测 `min_obs_dist=0.45m` 将默认安全半径上调至 `obs_safe=0.85m`、`r_lidar_min=0.35m`。

## 对 agent 的影响
做林区多机可视化或在线树干检测时，必须将“全高存储点云”与“RViz 树干带显示点云”分离，并先跑合成真值校准测试再解读真实点云覆盖率。
