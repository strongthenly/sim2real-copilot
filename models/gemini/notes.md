# gemini 行为观察记录

记录在本项目中观察到的、**该模型特有**的行为。每条写明日期和对应的 trajectory 或 eval 编号。

| 日期 | 观察 | 证据 | 应对（是否已写入 adapter.md） |
|---|---|---|---|
| 2026-12-06 | 长对话（上下文 >250k tokens）下，单轮尝试一次生成 500+ 行大文件 + 长思考（流式持续 >60s）极易触发本地代理 `127.0.0.1:7899` 的 SSE `stream reading error: unexpected EOF` 连续断线重试死循环 | 对话 `03c144fc-70d5-4aab-8d5d-3bbc4394c5db` steps 146–229（精确每 60~90s EOF） | 已写入 `adapter.md`：大改动拆分为 ≤250 行小模块 / 增量 `edit_file`，长会话及时提示 `/compact` |
| 2026-12-06 | 高密度林区点云中，2m×2m 栅格若仅用 5% 分位估地面，当单格树干点远超地面点（>20:1）时地面会被拉高 0.3m 导致 2D 分层错位 | `test_single_uav_95.py` 合成校准实测捕获 | 已修复 `estimate_ground_grid` 为有界低阶统计量并写入 `inbox/2026-12-06-single-uav-mid360s-tilt-2d95-coverage.md` |
