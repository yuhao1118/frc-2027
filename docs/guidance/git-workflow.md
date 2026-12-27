# Git 规范

`main` 是经评审的基线。[开工](#spec-与分支的关系) · [合入前复核](#合入前复核) · [合入后清理](#合入后清理)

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

先[判断是否续改](spec-driven-development.md#先找当前任务)。进行中的任务沿用已有 worktree、分支和 PR。只读调查无需创建工作区。新任务默认在写 spec 前从最新 `origin/main` 建任务分支和独立 worktree，Fast path 在改动前同样执行。已合入的任务再续改，从新基线建工作区，沿用原 spec。

从主克隆根目录检查已有工作区并同步远端。拉取失败时先恢复同步，避免用过期的本地分支开工。

```sh
git status --short --branch
git worktree list
git fetch --all --prune
```

确认同步成功后，替换示例分支和路径，创建并进入任务目录。

```sh
git worktree add --no-track -b feature/example-task ../frc-2027-example-task origin/main
git -C ../frc-2027-example-task status --short --branch
cd ../frc-2027-example-task
```

按本仓库的默认映射，`--prune` 清除远端已删除分支的本地跟踪引用，本地分支和 worktree 另行清理。`--no-track` 避免把任务分支的上游设为 `origin/main`。无需切换或更新主克隆的本地 `main`。保留原工作区的未提交改动，进入任务目录后重读根规则和适用主文，按 [spec 流程](spec-driven-development.md)实施。

## 合入前复核

验收后、准备交付或合入 PR 时，按目录看整个任务，再逐文件读差异。以下以目标分支 `main` 为例。

```sh
git fetch origin --prune
git diff --name-status --find-renames origin/main...HEAD
git diff origin/main...HEAD
git status --short --untracked-files=all
git diff --cached
git diff
```

- 前两条 diff 看分支已提交的内容。再查暂存、未暂存和未跟踪文件，单独打开新文件，确认交付没有漏项。合入前核对 PR 的源分支和最新提交与所评审的版本一致。
- 对照需求和预计布局，[复核职责与依赖](software-design.md#按最终改动复核)。先看每个目录的分工是否清楚，再逐个文件判断去掉它会影响什么。清除本次引入的无关改动、废弃入口和多余文件，按[版本管理范围](#版本管理范围)区分临时产物和正式证据。保留原有的无关改动，不带进 PR。
- 在已有结果里简述布局偏差和清理结论。清理后重跑受影响的检查并复核最终差异。若 PR 又有更新，合入前复查变化部分。

## 提交与合并

完成后先给用户 review 实际改动与验证结果。提交、合并、推送仍需用户明确要求；要求“review 后本地合入”时，review 完成前不合入 `main`，本地合入也不等于获准推送。

## 合入后清理

每次确认合入成功后，只清理本任务的开发分支和独立 worktree。PR 仅关闭、排队或检查通过都不能作为已合入的依据。

1. **核对合入结果。** 确认 PR 已合入目标分支，记下合入时源分支的最后一个提交。仅本地合并时，核实目标分支已包含任务提交，跳过远程清理。其他任务仍在用的分支或工作区保留并说明。
2. **清理远程分支。** GitHub 的 **Settings → General → Pull Requests → [Automatically delete head branches](https://docs.github.com/en/repositories/configuring-branches-and-merges-in-your-repository/configuring-pull-request-merges/managing-the-automatic-deletion-of-branches)** 可自动删除源分支。执行 `git fetch origin --prune` 后查看 `git branch -r`。若仍存在，确认是本仓库的任务分支且仍指向合入时的源提交，在授权范围内删除并再次核实。分支保护或规则阻止删除时说明原因，不绕过限制。
3. **移除本地 worktree。** 回到主克隆，用 `git worktree list` 确认路径和分支，用 `git rev-parse feature/example-task` 核对源提交，再看 `git -C ../frc-2027-example-task status --short --ignored`。提交不符、有未提交改动或有待保留的未跟踪或忽略文件时，保留并说明。确认安全后执行 `git worktree remove ../frc-2027-example-task`，不强制移除。
4. **删除本地分支。** 移除工作区成功后执行 `git branch -d feature/example-task`。本地 `main` 落后、压缩合并或变基合并都可能让 Git 无法判定已合入。只有已核实 PR 合入成功、本地分支最新提交与合入时的源提交完全一致且无人继续使用时，才可对该分支用 `-D`。最后用 `git worktree list` 和 `git branch -a` 核对并说明残留项。

## 版本管理范围

源码、标准工具输入与产物、必要配置、开发 spec 和验收记录进入版本管理。物理参数变化后在官方 Choreo 同步模型并复测当前路线。

- **正式交付**包含[验收报告](acceptance.md#带图验收报告)及正文引用的全部 AdvantageScope 截图。获准提交时一起纳入 Git，用 `git status --short` 和 `git ls-files -- <任务目录>/assets/` 核对截图已暂存或跟踪，路径和大小写与正文一致。报告的证据引用（包括图片和链接）不得指向本机绝对路径、`file://`、`computer://`、`logs/` 或 `.trae/` 中未跟踪的文件。提交前按 [验收记录要求](acceptance.md) 核对正文和证据；过程素材未入库时用报告内的测量摘要与重跑方法代替引用。
- **过程素材**如原始日志、CSV、临时截图和图表、录屏、诊断输出、JUnit HTML 等，留在被忽略的 `.trae/` 或 `logs/`。构建目录、下载工具和缓存不入库。
