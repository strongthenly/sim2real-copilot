---
id: F-候选-2026-12-04-b
title: 多机穿林实时 LiDAR CBF 避障的“扇区楔形锁死”与林间净空口径（M1）
layer: L1 / L8 / L10
status: 候选
report_level: 后端联通
scope: {airframe: fouruav (3-UAV sim), stack: ROS1 swarm_bridge (swarm_safety_core + swarm_safe_controller + swarm_global_mapper)}
evidence:
  - offline: ~/swarm_ws make test（18 棵密林树干 26.5 m 穿越 + 二阶滞后仿真：min_trunk_clear=0.748m, min_uav_dist=2.365m, recovery_shape=0.061m, recovery_track=0.159m）
  - live: 2026-12-04 m1_run_20261204_174010.csv + rosout.log（20 m 穿林 new_collisions=0，obs_active=40.8%，min_uav_dist=2.924m，min_obs_dist=0.450m；global_map_20261204_174051.pcd 融合 290,660 体素，多机重合 55.6%）
eval_case:
---

## 症状（离线密林闭环回归中暴露的 3 类卡死）
1. **远目标压垮避障**：参考点继续前移时，未限幅的标称跟踪速度 `u_nom` 涨到 10+ m/s，完全淹没绕障切向速度，叠加 CBF 投影后在第一棵树前死锁停住（`recovery_track=25.09m`）。
2. **宽树干多扇区楔形锁死（Wedge-lock）**：对单棵圆柱树干正面的所有角度扇区同时施加线性半空间 CBF 约束时，左右两侧弧面点法向形成楔形，直接抵消掉切向滑移速度。
3. **林间净空口径过大**：按 `r_obs_safe=1.05m` 设置时，两棵间距 2.35 m（表面净距 1.75 m）的松树树干在几何上需要 `2×1.05=2.10m` 通道，被硬 CBF 判为不可通行。

## 根因与修法（已写入 `swarm_safety_core.py`，离线通过，待 AirSim 实飞验证）
1. **先限幅再避障**：将标称编队速度 `u_nom` 先截断到 `v_max`，再叠加避障排斥与切向滑移。
2. **角度局部极小值过滤**：在 18 扇区障碍提取中仅保留局部距离极小扇区（`d_s <= d_{s±1}`），确保每棵独立树干只贡献 1 条最近表面法向约束，彻底消除侧弧楔形锁死；同时排斥力按最大权重归一化（不随树干所占扇区数成倍放大）。
3. **同侧锁定切向滑移（Side-locked tangent）**：依据飞机相对树干的当前横向偏移锁定左/右绕行侧，消除势场鞍点左右抖动。
4. **贴合实机尺寸的树林净空**：对约 0.5–0.6 m 机身，默认 `r_obs_safe=0.75m`（实留 ~0.45 m 桨尖净空，与 FUEL 防撞参数一致）、`r_obs_influence=1.90m`、`r_uav_safe=1.55m`。

## 容易误判成
“测试里 `recovery_shape < 0.25m` 通过了就说明穿林成功”——若不同时断言全局前进误差 `recovery_track < 0.80m`，三机卡在第一棵树前保持完美三角形也会假通过（尺子必须同时量净空、队形与全程推进）。
