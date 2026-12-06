---
id: K-候选-2026-12-06-a
title: Liyumen X8 MID-360S 前倾 22.5° 安装建模、外参旋平与单机真 2D (θ,z) ≥95% 树干覆盖体系
layer: L1 / L6 / L7 / L8
status: 候选
report_level: 离线通过
scope:
  airframe: fouruav / Liyumen X8 (CustomDrone)
  firmware: AirSim SimpleFlight (UE4.27) + WSL ROS1 Noetic (swarm_bridge single-UAV mode)
  sensors: [Livox MID-360S (native -7..+52 deg, mounted Pitch=-22.5 deg forward)]
  config:
    - C:\Users\<USER>\Documents\AirSim\settings.single_mid360s.json
    - ~/swarm_ws/src/swarm_bridge/config/single_uav.yaml
    - ~/swarm_ws/src/swarm_bridge/launch/single_uav.launch
    - ~/swarm_ws/src/swarm_bridge/scripts/airsim_rpc.py
    - ~/swarm_ws/src/swarm_bridge/scripts/airsim_swarm_bridge.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_forest_metrics.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_forest_core.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_global_mapper.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_inspection_planner.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_inspector_node.py
    - ~/swarm_ws/src/swarm_bridge/scripts/single_test_all.sh
evidence:
  real: []
  sim:
    - mesh_measurement: SM_CustomDrone_GroundSafe.obj (1:1 405x405mm Liyumen X8) -> MID-360S optical center NED (+0.094, 0, -0.064) m, forward Pitch = -22.5 deg
    - offline_extrinsic: test_single_uav_95.py (test_mid360s_extrinsic_leveling) -> max leveling error 8.85e-7 m
    - offline_calibration: test_single_uav_95.py (test_2d_95_synthetic_calibration) -> full=100%(done), half-height=50%(not_done), 1-side=candidate, occluded raw=66.7%/reach=100%, solid bush & 45deg branch=0 FP
    - offline_ab_raycast: test_single_uav_95.py on PineForest v5 tree layout + 6 shrub distractors -> Baseline(Pitch=0, fixed-yaw): raw=94.6%, done=9/10(90%), path=184m vs Upgraded(Pitch=-22.5, active-yaw): raw=99.4%, reach=99.4%, done=10/10(100%), path=143m (-22%), FP=0
  source:
    - knowledge/domains/KB_forest.md
    - knowledge/gap-ledger/GAP-0001-mid360-vertical-fov.md
---

## 现象与问题
1. 多机仿真表明单靠增加无人机数量无法根本解决单棵树漏扫/假完备问题；原 1D 12 扇区判据把 `AGL 0.8~3.2 m` 拍扁，半高扫描即可误判 100% 达标，且存在假圆回退。
2. 实机 `Liyumen X8`（`CustomDrone` 模型）的 MID-360S 并非水平安装，而是机头上方前倾 `22.5°`（光心 NED `(+0.094, 0, -0.064) m`），原生垂直视场 `-7°~+52°` 在机体系前向实际变为 **`-29.5°~+29.5°`**（后向 `+15.5°~+74.5°`）。
3. 离线合成校准还暴露 `estimate_ground_grid` 原 5% 分位在 0.10m 高密点云单格树干点数远超地面点数（20:1）时会被拉高（如 `0.0 m -> 0.31 m`）。

## 根治方案
1. **传感器真实安装建模 + 桥接外参旋平**：AirSim 单机配置启用 `VerticalFOV: -7..+52`、`Pitch: -22.5`、`X=0.094, Z=-0.064`；`airsim_swarm_bridge.py` 用 `transform_sensor_ned_to_body_flu` 将 `SensorLocalFrame` 倾斜点云旋平至水平 `base_link` FLU，防止倾斜雷达把建图和地面估测全部建歪。
2. **5 阶段 3D 树干几何门 + 真 2D `(θ, z)` ≥95% 四合一完备度判据**（`swarm_forest_metrics.py`）：
   - 8 层切分 + 跨层轴偏移门 + 3D PCA 竖直度/细长度门 + Huber-IRLS 稳健圆拟合（去假圆回退）+ 空心树皮壳/实心灌木核门 + `confirmed/candidate` 两级状态；
   - `12×4 = 48` 表面面元（`patch_min=2`）+ `24×4` 独立细口径核验 + 遮挡可达分母（同时输出 `cov_2d_raw` 与 `cov_reachable`）+ 四合一达标（`confirmed` & `cov_reachable >= 95%` & 原始下限 & 最大连续角缺口 `<= 30°`）；
   - `estimate_ground_grid` 改用稳健低阶顺序统计量 `k = min(max(1, int(0.01*m)), 5, m-1)`，同时抗地下离群点与高密树干拉偏。
3. **单机主动偏航 + 分层自适应高度规划**：`swarm_inspector_node.py` 增加 `Twist.angular.z` 偏航跟踪，SCAN 时机头始终对准目标树干以吃满 `-29.5°~+29.5°` 前向视场；缺失底层/顶层时自适应调整 AGL（`1.65 m / 2.40 m`），相邻多扇区联合增益评分，连续 2 次无增益或无无碰撞 LOS 视点时标记面元 `OCCLUDED` 防死循环。

## 对 agent 的影响
- 凡涉及 `Liyumen X8` / `CustomDrone` 仿真，必须按 `Pitch = -22.5°` + `airsim_swarm_bridge` 外参旋平建模，并在规划/控制侧主动让机头朝向目标或航向；
- 凡高密度（`0.10 m`）林区点云地面提取，禁止单纯用 5% 分位而不限制序数上限，防止单格树干/冠层体素压过地面点。
