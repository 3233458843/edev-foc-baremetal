# FOC 驱动框架开发约定

在本仓库开发时，按任务读取项目内对应的 skill，以用户当前需求确定改动范围。

- 设计或修改驱动接口、板级 PORT、故障处理或控制环实时路径时，使用 [EDEV 驱动规范](.agents/skills/edev-driver-framework/SKILL.md)。
- 编写、修复或重构代码时，使用 [Karpathy 编码指南](.agents/skills/karpathy-guidelines/SKILL.md) 明确假设、改动范围和可验证的结果。
- 选择实现方案、审查改动或审计仓库时，使用 [Ponytail](.agents/skills/ponytail/SKILL.md) 中对应的章节。精简实现时保留保护逻辑、板级校准和实时约束。
