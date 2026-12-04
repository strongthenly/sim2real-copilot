---
id: F-候选-2026-12-04-a
title: AirSim 多机高速发 moveByVelocity 导致编队剧烈震荡与数米滞后——rpclib 4 线程与单连接 FIFO 积压
layer: L8 / L10
status: 候选
scope: {airframe: fouruav (3-UAV sim), stack: AirSim UE4.27 SimpleFlight + ROS1 swarm_bridge}
evidence:
  - 2026-12-04 rosout.log（FORM 队形误差 0.44→1.03→0.40→0.55 m 震荡，MOVE 跟踪误差飙至 3.24 m）
  - AirSim 源码 MultirotorApiBase.cpp:237-253（moveByVelocity 阻塞等待 duration）
  - AirSim 源码 RpcLibServerBase.cpp:67-76（rpclib 仅 4 个服务端工作线程）
eval_case:
---

## 症状
3 机 SimpleFlight 编队闭环在 15 Hz 发布 `/uav*/cmd_vel` 时，桥节点日志 0 报错，但飞机队形误差在 0.4–1.0 m 之间反复呼吸式震荡，跟随移动参考点时误差一路涨到 3.24 m，停下后 5 秒仍无法收敛。

## 先分类
- 坐标系 / 符号反了？（否：误差方向正确，最终大致朝目标移动）
- 仅控制增益没调好？（部分因素：缺速度观测器，但不足以解释 3.24 m 滞后与反复反弹）
- RPC 控制链路在服务端排队积压？（本例核心根因）

## 根因
1. AirSim `MultirotorApiBase::moveByVelocity` 内部执行 `waitForFunction(..., duration)`，会阻塞占用服务端线程整整 `duration` 秒。
2. `RpcLibServerBase` 默认只开 **4 个工作线程**，且单条 TCP 连接内的请求严格按 FIFO 顺序串行分发。
3. 在单 TCP 连接上以 15 Hz 流水线发送 `duration=0.35 s` 的速度指令，相当于每秒塞入 5.25 秒的指令，TCP 缓冲区迅速积压上百条过期速度指令，导致无人机长期执行数秒前的旧指令；同时 3 架机占满 3/4 个线程，挤压传感器轮询。
4. 叠加控制层：仅领机锚定（`b=[1,0,0]`）且无分布式速度观测器时，移动参考轨迹本身也会引入 $3\|\dot r\|/k_p$ 的稳态拖尾误差。

## 判据 / 证据
- 离线二阶惯性仿真在零排队下 `MOVE` 跟踪误差应 <0.5 m；若实测 AirSim 中出现秒级响应迟钝、停止发指令后飞机仍继续按旧方向滑行，即为 TCP FIFO 积压。

## 修复（已实测复验，后端联通）
- 桥节点改为每机**单槽最新值覆盖（latest-command-wins）+ 同步短步长 `cmd_vel_duration=0.08 s`** 的独立控制线程，彻底消除 TCP 队列积压；`imu_rate` 设为 20 Hz 为共享的第 4 个传感器线程留足余量。
- 编队控制层加入**分布式参考速度观测器** $\hat v_i$（依然仅 `uav1` 知道 $\dot r(t)$）与相对速度阻尼。
- 实测前后对比（2026-12-04 `rosout.log` + RViz 截图）：`FORM` 震荡消失、航迹笔直平行；`MOVE` 最大跟踪误差 `3.24 m → 2.28 m`；`HOLD` 结束跟踪误差 `1.23 m → 0.45 m`（↓63%），最终队形误差 `0.12 m`，三机点云在全局 `world` 系完美重合于同一批树干。

## 容易误判成
“SimpleFlight 动力学太差”或“只靠调大 PID 比例增益就能压住滞后”（在 FIFO 积压未消前，调大增益只会让震荡更剧烈）。
