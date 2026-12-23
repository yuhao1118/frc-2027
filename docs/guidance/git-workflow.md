# Git 规范

`main` 是经评审的基线。同一任务优先沿用已有分支和 PR。需要隔离时用独立 worktree。

## 分支、提交和 PR

| 对象 | 默认写法 | 示例 |
| --- | --- | --- |
| 分支 | `<前缀>/<主题>`。主题用 2–4 个小写英文单词，连字符分隔 | `fix/elevator-reset` |
| 提交首行 | `type(scope): 英文动词短句`，范围可省，整行建议不超过 50 字符 | `fix(elevator): correct homing timeout check` |
| PR 标题 | 用中文说清一个主要变化，建议不超过 24 字符。省去类型前缀、次要改动和测试结果 | 修复电梯复位超时判断 |
| PR 正文 | 默认两行，写改动影响和验证结果。有风险或需要评审者决定时再加一行，正文建议不超过 120 字符（链接地址除外） | 见下例 |

分支前缀按任务选 `feature/`、`fix/`、`refactor/` 或 `docs/`。Codex 新建分支默认用 `codex/`，如 `codex/frc-calibrate`。已有分支不用为格式改名。

一次提交聚焦一个目的。常用类型为 `feat`、`fix`、`refactor`、`docs`、`test`、`build`、`ci`、`chore`。范围用模块名。提交信息用英文。首行用动词原形开头说明具体变化，避免笼统的 “update code”。需要解释原因或兼容影响时，空一行再写英文正文。

**PR 示例**

> 新增机构标定助手
>
> - 学生可从现象或日志开始调参，导师可接手复核。
> - 已用仿真日志和教学数据验证，未上实车。

新 PR 默认草稿。更新时按整个分支的最终差异重写摘要，不逐次追加。长篇设计、操作步骤、验收表和截图留在 spec 或报告，按需给一个链接。涉及硬件、安全或不兼容变更时，优先写清风险和未验证项。普通文档改动写实际检查即可。

获准合并时，检查 Git 自动生成的提交信息，将带入的中文 PR 标题或正文改写为英文。压缩合并时按提交首行格式概括整个 PR，删去自动拼接的提交列表。

## spec 与分支的关系

需求收集时就可以创建任务分支或干净 worktree，用来调研和编写 spec；这不等于获准实施。Full / Lite 当前版本获用户 review 批准后，在同一任务工作区实施；Fast path 说明理由后实施。详细规则见 [spec 驱动开发](spec-driven-development.md)。

例如，从主克隆根目录创建与它同级的干净 worktree（把示例主题换成本次任务名）：

```sh
git status --short --branch
git worktree list
git worktree add -b feature/example-task ../frc-2027-example-task main
git -C ../frc-2027-example-task status --short --branch
```

这些 Git 命令也可在 Windows PowerShell 执行。进入新 worktree 后再写 spec 和实施；不要把原工作区的未提交改动自动复制、重置或清除。

## 提交与合并

完成后先给用户 review 实际改动与验证结果。提交、合并、推送仍需用户明确要求；要求“review 后本地合入”时，review 完成前不合入 `main`，本地合入也不等于获准推送。

日常检查使用 `git status --short --branch` 和 `git diff`；新增文件用文件内容及验收报告评审。

## 版本管理范围

源码、标准工具输入与产物、必要配置、开发 spec 和验收记录进入版本管理。物理参数变化后在官方 Choreo 重新求解路线。

- **正式交付**包含[验收报告](acceptance.md#带图验收报告)及正文引用的全部 AdvantageScope 截图。获准提交时一起纳入 Git，用 `git status --short` 和 `git ls-files -- <任务目录>/assets/` 核对截图已暂存或跟踪，路径和大小写与正文一致。报告的证据引用（包括图片和链接）不得指向本机绝对路径、`file://`、`computer://`、`logs/` 或 `.trae/` 中未跟踪的文件。提交前按 [验收记录要求](acceptance.md) 核对正文和证据；过程素材未入库时用报告内的测量摘要与重跑方法代替引用。
- **过程素材**如原始日志、CSV、临时截图和图表、录屏、诊断输出、JUnit HTML 等，留在被忽略的 `.trae/` 或 `logs/`。构建目录、下载工具和缓存不入库。
