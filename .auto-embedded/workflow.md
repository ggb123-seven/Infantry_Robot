# auto-embedded 工作流

本文件为项目任务流程提供按需参考。根据任务大小和风险选择需要的步骤，不要求每轮声明阶段，也不因阶段标记自动暂停。用户当前明确指令优先于本文件及任何 skill。

知识库与专项流程按需读取：主题相关时查 `.auto-embedded/refs/index.md`；需要比赛、MATLAB、板级、手册或网表流程时查 `.auto-embedded/modes/index.md`。长任务可拆分证据收集、实现和验证工作，按实际需要安排角色。

---

[workflow-state:RESEARCH]
需要调查时，核对芯片、库、驱动、规格和硬件约束，并把关键证据记入当前任务。资料不足且会影响实现时，再向用户确认。
[/workflow-state]

[workflow-state:INNOVATE]
存在多种可行方案时，比较资源占用、兼容性和维护成本，说明取舍。
[/workflow-state]

[workflow-state:PLAN]
较大或高风险改动先确定涉及文件、接口、约束和验证方式。只有超出既有授权或涉及不可逆操作时才等待确认。
[/workflow-state]

[workflow-state:EXECUTE]
完成已授权的实现，采用与风险相称的检查。记录重要决策和验证结果；不要求每个小步骤单独确认或提交快照。
[/workflow-state]

[workflow-state:REVIEW]
按改动范围验证构建、测试、硬件约束和代码质量。记录未能验证的部分及其原因，再沉淀可复用决策。
[/workflow-state]