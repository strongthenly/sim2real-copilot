---
id: F-候选-2026-12-04-d
title: 林下仿地正反馈爬升棘轮（GAP-0001 -7° 视场 × 8.5m 半径把树枝误判为地面）
layer: L1 / L6 / L8
status: 候选
report_level: 后端联通
scope:
  airframe: fouruav (3-UAV sim)
  firmware: AirSim SimpleFlight (UE4.27) + WSL ROS1 Noetic (swarm_bridge M3)
  sensors: [TwinLidarPreview (-7~+52 deg -> -52~+52 deg)]
  config:
    - settings.swarm_3uav.json
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_safety_core.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_forest_core.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_global_mapper.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_inspector_node.py
evidence:
  real: []
  sim:
    - live_run_fault: collision_report_20261204_191234.md & rosout.log — 310s 全程 0 碰撞但 SCAN 阶段 180s 飞了 62 个视点覆盖率仅 64.5%->64.9%；查日志发现 3 机从 t=60s 起棘轮爬升至 z=11~22m（对应真值地面仅 -5.2~+8.7m），而报告因用自估地面仍假装显示 AGL 0.85~2.02m
    - offline_regression: test_offline.py (test_m3_anti_ratchet_under_7deg_and_52deg_fov) — FOV=-52° max_err=0.27m AGL=[1.71,2.00]m；FOV=-7°(无hint) AGL=[2.00,2.72]m；FOV=-7°(+全局地形hint) max_err=0.21m AGL=[2.00,2.19]m
    - live_run_verified_after_fix: trees_coverage_20261204_193913.csv & rosout.log — 重启 UE4 启用对称 -52~+52° 视场 + 防棘轮仿地后，全程 345s 保持 0 碰撞，三机高度随山坡贴地起伏(uav1:-2.7~+1.9m, uav2:-4.5~+1.5m, uav3:+1.2~+11.7m 后顺坡回 +1.4m)；三机联合均值 64.7% -> 82.8%(+18.1%)、中位数 58.3% -> 91.7%(+33.4%)、达标率 21.5%(35/163) -> 64.2%(88/137，含 46 棵 100% 闭环)、SCAN 180s 净拉升 +8.5%(+25 棵达标)、融合体素 479k -> 1.345M
  source:
    - knowledge/gap-ledger/GAP-0001-mid360-vertical-fov.md
    - knowledge/domains/KB_forest.md
verified_at: 2026-12-04
revalidate_on: [重启 UE4Editor 使 -52~+52 deg FOV 生效后复测林下巡检]
---

## 现象
- 首次 3 机林下协同巡检（330 s）表面指标 `AirSim 碰撞=0`、检出 `163` 棵树、62 个 `SCAN` 视点 0 超时，但 `SCAN` 180 s 期间达标树仅 `31 -> 34` 棵、平均覆盖率几乎原地踏步（`64.5% -> 64.9%`）。
- 核查 `rosout.log` 与 `global_map` PCD 真值发现：3 机实际一路爬升到了 `z = 11 ~ 22 m`（树冠之上），并且树干检测把部分高空冠层误检导致 ROI 树数虚高（真实 ROI 仅 87 棵）。

## 根因
1. **视场盲区 × 小采样半径触发正反馈棘轮**：`VerticalFOVLower = -7°` 在 `AGL = 2.0 m` 时地面盲区半径达 `2.0 / tan(7°) = 16.3 m`；`estimate_per_uav_ground` 只在 `r <= 8.5 m` 内取 `z < uav_z - 0.75 m` 的 35% 分位，根本打不到地面，只打到树干和低枝（`uav_z - 0.9 m`），于是误判地面抬高 `+1.1 m` → 飞机爬升 `+1.1 m` → 循环拉高至 `22 m`。
2. **报告自引用遮蔽真相**：`CollisionReportTracker` 用控制器自估的 `grounds` 算 `AGL`，掩盖了世界高度已爬升至 `22 m` 的事实。

## 根治方案
1. **修复仿真雷达垂直视场**：`settings.swarm_3uav.json` 与生效 `settings.json` 将 `TwinLidarPreview` 改为对称全向垂直视场 `VerticalFOVLower: -52, VerticalFOVUpper: 52`（消除下方视场角不对称与盲区，需重启 UE4Editor 生效）。
2. **防棘轮双环仿地 + 全局地形锚定**：
   - `swarm_global_mapper.py` 通过 `/swarm/trees_json` 同步发布融合地形栅格 `ground_map`（`2 m` 格网 5% 分位 + 5×5 坡面稳健滤波）；
   - `estimate_per_uav_ground` 改用严格腹下门限 `z < uav_z - 1.05 m` + 近环 `1.2~6.5 m`（15% 分位）/ 远环 `6.5~16.5 m` 回退 + 与 `ground_map` 融合且限制高于融合地形不超过 `+0.70 m`。
3. **报告与补扫加固**：`CollisionReportTracker` 改为同时审计**世界高度 Z 范围**与**相对全局融合地形的真实 AGL 范围**（`AGL > 3.5 m` 自动标红警告）；`SCAN` 视点离树距 `view_standoff` 由 `2.4 m -> 2.8 m`，终端状态行实时打印 `Z=[z1,z2,z3]`。

## 对 agent 的影响
- 验收仿地飞行与林下覆盖率时，**禁止只看控制器自算的 AGL 或“0 碰撞”标题**，必须把无人机世界坐标 `Z` 与点云真值地面逐点比对；所有仿地估测必须带“下视角盲区”离线防爬升回归测试。
