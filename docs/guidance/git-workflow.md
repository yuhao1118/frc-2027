# 分支管理

`main` 用作经评审的基线。日常修改在 `feature/<主题>`、`fix/<主题>`、`refactor/<主题>` 或 `docs/<主题>` 任务分支进行；需要隔离工作区时使用独立 worktree。验收记录注明分支、基线与结果。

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

- **正式交付**包含[验收报告](acceptance.md#带图验收报告)及正文引用的全部 AdvantageScope 截图。获准提交时一起纳入 Git，用 `git status --short` 和 `git ls-files -- <任务目录>/assets/` 核对截图已暂存或跟踪，路径和大小写与正文一致。图片引用不得指向本机绝对路径、`file://`、`logs/` 或 `.trae/`。
- **过程素材**如原始日志、CSV、临时截图和图表、录屏、诊断输出、JUnit HTML 等，留在被忽略的 `.trae/` 或 `logs/`。构建目录、下载工具和缓存不入库。
