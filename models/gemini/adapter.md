# Gemini 专属补充

入口：仓库根目录的 `GEMINI.md`（Gemini CLI / Antigravity 自动或按需读取），它引用 `models/core_prompt.md` 和本文件。通过 API 使用时，把 `models/core_prompt.md` 与本文件拼接为 system prompt；`evals/run_eval.py` 会自动完成拼接。

- 知识文件很大时（例如 `KB_control-stack.md` 约 44 万字节），先定位章节再按行读取片段，不要整份硬读。
- 诊断类问题严格先给现象分类与排查顺序，再给修复方案；结论必须写明知识出处与四级汇报等级（已编写 / 离线通过 / 后端联通 / 实飞通过）。
- 修改机载或仿真代码/配置时，遵循总纲 4.2：先备份、贴 diff、留回退方式。
- 每次完成工作后，将符合本知识库规范的候选知识写入 `models/gemini/inbox/`（遵循 `knowledge/faults/TEMPLATE.md` 或 `knowledge/gap-ledger/TEMPLATE.md`），行为观察记入 `models/gemini/notes.md`，脱敏轨迹记入 `trajectories/curated/`；推送前必须运行 `python tools/check_secrets.py .` 确保结果为 0。
