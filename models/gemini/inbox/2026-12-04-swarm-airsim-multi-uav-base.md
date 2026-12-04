---
id: GAP-候选-2026-12-04-a
title: AirSim 多机 SimpleFlight 底座的局部出生坐标系、时钟模式与轻量 RPC 规范
layer: L7 / L8 / L10
status: 候选
report_level: 后端联通
scope:
  airframe: fouruav (CustomDrone BP_CustomDrone_GroundSafe, 3-UAV sim)
  firmware: AirSim SimpleFlight (UE4.27) + WSL ROS1 Noetic (ros1-twin)
  sensors: [Barometer, TwinImu, TwinLidarPreview (-7~52 deg)]
  config: [C:\Users\<USER>\Documents\AirSim\settings.swarm_3uav.json, ~/swarm_ws/src/swarm_bridge/config/swarm_3uav.yaml]
evidence:
  real: []
  sim:
    - offline: ~/swarm_ws make test (lint + test_offline.py + roslaunch --nodes/--dump-params)
    - live: 2026-12-04 rosout.log (3-UAV takeoff OK, RViz 3-color LiDAR aligned on same tree trunks, HOLD final shape_err=0.12m / track_err=0.45m)
  source:
    - knowledge/domains/KB_swarm.md
    - knowledge/domains/KB_airsim.md
verified_at: 2026-12-04
revalidate_on: [更换 AirSim 场景关卡, 升级到多机 PX4 SITL, 修改出生点坐标]
---

## 差异 / 关键实测事实
1. **单机 PX4 与多机 SimpleFlight 的时钟配置冲突**：单机 PX4 孪生使用的 `"ClockType": "SteppableClock"` + `"LockStep": true` 依赖 PX4 步进；切换到多机 `SimpleFlight` 必须移除这两项，否则无 PX4 连接时仿真不会按实时推进。
2. **AirSim 多机坐标系陷阱**：`getMultirotorState` / `simGetGroundTruthKinematics` 返回的位置与 `moveToPosition` 接收的目标位置，均以**每架飞机各自在 `settings.json` 中的出生点 `(X, Y, Z)` 为原点**（局部 NED），而非全局世界原点。直接发给 ROS 会导致多机在 RViz 中全部重叠在 `(0, 0, 0)`。
3. **免依赖多机 RPC**：`ros1-twin`（Ubuntu 20.04 / Python 3.8）未安装 `airsim` / `msgpackrpc`，但可直接复用 `msgpack` TCP Socket；对高频控制（`moveByVelocity` / `moveToPosition`）需采用独立后台读包线程的流水线异步调用，避免同步等待 `duration` 阻塞 ROS 回调。
4. **ROS1 Noetic launch 离线校验**：`roslaunch` 不支持 `--dry-run`（会报错 `no such option`），正确离线校验命令为 `roslaunch --nodes` 与 `roslaunch --dump-params`。

## 补偿方式
- **AirSim 侧**：保留单机备份 `settings.single_px4.bak.json`，独立维护 `settings.swarm_3uav.json`（3 架 `SimpleFlight`：`Drone1(0,0,0)` / `Drone2(0,3,0)` / `Drone3(0,-3,0)`，沿用 `CustomDrone` 外观与树林传感器配置）。
- **ROS 侧**：新建独立工作区 `~/swarm_ws`（不污染 `~/twin_ws` / `~/fuel_ws`），在 `airsim_swarm_bridge.py` 中统一完成 `local NED + spawn_ned <-> global ROS NWU` 转换，并以 `swarm_rviz` 命名 RViz 节点防撞名。

## 对 agent 的影响
后续扩展多机编队、协同探索或切换回单机 PX4 时，必须核对 `settings.json` 与 `swarm_3uav.yaml` 中各机 `spawn_ned` 一致，且改完 `settings.json` 必须完整重启 `UE4Editor.exe`。
