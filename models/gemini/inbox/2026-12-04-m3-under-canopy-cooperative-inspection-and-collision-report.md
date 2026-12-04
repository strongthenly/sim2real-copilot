---
id: EXP-候选-2026-12-04-c
title: 多机林下协同主动巡检（EXPLORE→SCAN→RTH）、水平机间+Z-CBF 防破顶与全流程碰撞报告（M3）
layer: L6 / L8 / L10
status: 候选
report_level: 离线通过
scope:
  airframe: fouruav (3-UAV sim)
  firmware: AirSim SimpleFlight (UE4.27) + WSL ROS1 Noetic (swarm_bridge M3)
  sensors: [TwinLidarPreview (-7~52 deg)]
  config:
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_inspection_planner.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_inspector_node.py
    - ~/swarm_ws/src/swarm_bridge/scripts/swarm_safety_core.py
    - ~/swarm_ws/src/swarm_bridge/scripts/airsim_swarm_bridge.py
evidence:
  real: []
  sim:
    - offline_unit_and_closedloop: test_offline.py (test_m3_cooperative_tree_inspection_and_collision_report) — EXPLORE 前沿互斥间距>=15.6m；SCAN 树干(θ,z)扇区互斥且按 GAIN_CLOSE 优先收尾近完成树、视点间距>=3.8m、超 max_tries=2 自动放弃；3机交叉穿林坡面闭环 clear=0.84m、min_uav_d=1.55m、AGL=[1.88, 2.37]m；CollisionReportTracker 准确导出 Markdown + UTF-8 BOM CSV
    - build_and_roslaunch: catkin_make + make test (LINT OK + ALL M1+M2+M3 OFFLINE TESTS PASSED + roslaunch --nodes/--dump-params OK + rosrun swarm_inspector_node.py --help OK)
  source:
    - knowledge/domains/KB_forest.md
    - knowledge/domains/KB_swarm.md
verified_at: 2026-12-04
revalidate_on: [首次 AirSim 3机实时林下巡检实测, 调整 GAIN_CLOSE/COST_SWITCH/view_standoff, 更换更密林区关卡]
---

## 决策背景与用户纠偏
- 高空蛇形或盲飞网格扫描在真实林区不现实（会穿入或飞越树冠、无法贴近补扫树干盲区）。
- 多机林下巡检应延续单机 `tree_scan_manager` 与 `KB_forest.md` 的**林下主动探索 + 绕树补扫**思路，并在运行中及结束后输出明确的**碰撞与近距险情报告**。

## 关键设计与离线踩坑修复
1. **三机林下协同架构（`EXPLORE -> SCAN -> RTH`）**：
   - `EXPLORE`：3 机独立按互斥林下前沿（`min_frontier_sep=14 m`）散开探图并持续通过 `/swarm/trees_json` 接收实时检出的树干与 `(θ, z)` 缺失扇区。
   - `SCAN`：按 `KB_forest.md` Eq. (3) $\text{score} = \frac{\text{gain}\cdot(1 + 2.0\cdot\text{frac})}{\text{dist} + 4.0\cdot\text{switched}}$ 贪心分配互斥的 `(tree_key, sector)` 视点（含树干 LOS 遮挡校验、视点间距 `>=3.0 m` 互斥、单扇区 2 次无进展/受阻自动放弃）。
   - `RTH`：所有可达未达标扇区处理完或到达时长预算后，林下安全返航至各自起点槽位。
2. **离线闭环抓出的 3 个林下多机安全坑（修复于 `compute_independent_safe_cmd`）**：
   - **坑 1（3D 机间排斥把飞机压向地面或顶进树冠）**：3D `diff = p_i - p_j` 在两机同高交会时会产生垂向分量，把一架压至 `AGL=0.92 m`、另一架顶至 `3.25 m`。改为**纯水平 XY 机间排斥 + 右手切向绕行 + 独立 Z-CBF 护栏**（`u_z` 在触达 `[gnd+1.1, gnd+3.2] m` 前即平滑减速），实测 `AGL` 严格收束在 `[1.88, 2.37] m`。
   - **坑 2（CBF 顺序冲突导致友机排斥把飞机推向树干）**：先做树干 CBF 再做机间排斥会把飞机侧向推至距树干仅 `0.336 m`。改为 **机间 CBF ↔ 静止树干 CBF 交替投影（3 轮）且以静止树干 CBF 收尾**，树干净距恢复至 `0.84 m`。
   - **坑 3（对向交会制动距离不足）**：将 `r_uav_influence` 由 `2.60 m` 提至 `3.20 m`、CBF 系数提至 `0.75`，交叉穿林 `min_uav_dist` 从 `1.432 m` 提升至 `1.55 m`。
3. **实时 + 事后全流程碰撞报告（`CollisionReportTracker`）**：
   - `airsim_swarm_bridge.py` 新增 `/swarm/collision_events` JSON 事件流（上报 `uav, object_name, pos, impact, speed_mps, penetration_depth`）。
   - `swarm_inspector_node.py` 实时刷红打印 `[COLLISION ALERT #N]` 并在 RViz 落红色 3D 碰撞钉；无论正常完成还是 `Ctrl+C` 中断，均在 `finally:` 自动打印并保存 `collision_report_<ts>.md`（含各机碰撞数、最小障碍/机间距、AGL 审计、碰撞明细、Near-Miss 险情段）与 `collision_events_<ts>.csv`。

## 对 agent 的影响
- 多机林下独立导航时，**禁止用 3D 球面排斥做机间避碰**，必须约束在水平 XY 平面并用 Z-CBF 锁死林下高度走廊，且机间 CBF 与静态障碍 CBF 必须交替投影并以静态障碍收尾。
