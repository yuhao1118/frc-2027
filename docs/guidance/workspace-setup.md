# 工作区搭建

第一次克隆本项目时，按下面的顺序安装依赖、初始化五份强队源码，再构建和运行。研究源码放在主克隆外一层，其他人的新电脑也执行这套流程，不依赖某台电脑已有目录。

| 步骤 | 操作 | 完成条件 |
| --- | --- | --- |
| 1 | 按环境指南安装 Git、JDK 25 与匹配的 WPILib | Java / javac 版本正确，本地 Maven 依赖可用 |
| 2 | 克隆本项目，或进入已有克隆 / worktree | 当前目录是要构建和开发的项目根 |
| 3 | 定位主克隆，初始化 `research/repos/` 中的五份源码 | 每个仓库来源正确，能读出 commit；已有目录得到复用 |
| 4 | 从项目根运行标准构建和交互仿真 | 分别记录构建、测试及实际仿真结果 |
| 5 | 需要生成资产时安装生成工具 | 按批准的开发任务调用官方 corvus / Choreo |

## 1. 安装环境

安装方式、版本、平台限制及官方链接见 [环境与依赖](environment.md)。编译需要 Git 2.31+、JDK 25 和 WPILib alpha-8 的依赖；Python 3.9+ 仅在生成 CTRE 常量时需要。

以下是当前 Maven 搜索目录旁的 JDK 示例；如果 JDK 安装在别处，改用自己的实际位置。不要把 macOS 路径复制到 Linux。

macOS：

```sh
export JAVA_HOME="$HOME/.wpilib/2027_alpha7/jdk"
export PATH="$JAVA_HOME/bin:$PATH"
java -version
javac -version
git --version
```

Linux（默认 XDG 目录；使用自定义 XDG 绝对路径时相应调整）：

```sh
export JAVA_HOME="$HOME/.local/share/wpilib/2027_alpha7/jdk"
export PATH="$JAVA_HOME/bin:$PATH"
java -version
javac -version
git --version
```

Windows PowerShell（默认公共安装目录，实际安装位置不同时调整）：

```powershell
$env:JAVA_HOME = "C:\Users\Public\wpilib\2027_alpha7\jdk"
$env:PATH = "$env:JAVA_HOME\bin;$env:PATH"
java -version
javac -version
git --version
```

确认 Java / javac 输出 25，再继续。上述设置只影响当前终端；要长期生效，在自己的 shell 配置或系统环境设置中保存同样的值。

## 2. 克隆项目

从团队取得项目仓库地址并替换下面的 `PROJECT_URL` / `$projectUrl`。当前仓库没有配置 origin，本指南不虚构远端地址。已克隆项目的读者直接进入项目根或任务 worktree，继续第 3 节，不重复 clone。

macOS / Linux：

```sh
PROJECT_URL="替换为团队提供的仓库地址"
WORKSPACE_ROOT="$HOME/frc-workspace"
mkdir -p "$WORKSPACE_ROOT"
git clone "$PROJECT_URL" "$WORKSPACE_ROOT/frc-2027"
cd "$WORKSPACE_ROOT/frc-2027"
```

Windows PowerShell：

```powershell
$projectUrl = "替换为团队提供的仓库地址"
$workspaceRoot = Join-Path $env:USERPROFILE "frc-workspace"
New-Item -ItemType Directory -Force -Path $workspaceRoot | Out-Null
git clone $projectUrl (Join-Path $workspaceRoot "frc-2027")
Set-Location (Join-Path $workspaceRoot "frc-2027")
```

地址或 clone 命令出错时先处理失败，不继续后续步骤。工作目录可以自选，命令中的路径已加引号以支持空格。

## 3. 初始化研究源码

这是首次工作区初始化的必做步骤。研究源码用于 [技术调研](research.md)，不进入本项目构建 classpath，也不自动构建或部署参考队伍的机器人代码。

```text
工作目录/
├── frc-2027/                       主克隆
├── frc-2027-example-task/           可选的任务 worktree
└── research/
    └── repos/
        ├── 1678-2025/
        ├── 1678-2026/
        ├── 2910-2025/
        ├── 2910-2026/
        └── 254-2025/
```

从当前项目根或任意任务 worktree 执行对应系统的整个代码块。命令先用绝对 common-dir 找主克隆，再建立外层目录；不以任意 worktree 的父目录推断研究位置。它们只补缺失仓库，不默认 pull、覆盖或清除已有修改。

macOS / Linux：

```sh
PROJECT_ROOT=$(git rev-parse --show-toplevel)
MAIN_CLONE_ROOT=$(dirname "$(git rev-parse --path-format=absolute --git-common-dir)")
RESEARCH_REPOS="$(dirname "$MAIN_CLONE_ROOT")/research/repos"
mkdir -p "$RESEARCH_REPOS"

# 子 shell 中失败只结束本次初始化，不退出你的交互终端。
(
  while IFS='|' read -r name url; do
    target="$RESEARCH_REPOS/$name"
    if [ -e "$target" ]; then
      origin=$(git -C "$target" remote get-url origin) || exit 1
      if [ "$origin" != "$url" ]; then
        printf '请先核对已有仓库的 origin：%s\n' "$target" >&2
        exit 1
      fi
    else
      git clone --depth 1 "$url" "$target" || exit 1
    fi
    printf '%s commit: ' "$name"
    git -C "$target" rev-parse HEAD || exit 1
    git -C "$target" status --short || exit 1
  done <<'REPOSITORIES'
1678-2025|https://github.com/frc1678/C2025-Public.git
1678-2026|https://github.com/frc1678/C2026-Public.git
2910-2025|https://github.com/FRCTeam2910/2025CompetitionRobot-Public.git
2910-2026|https://github.com/FRCTeam2910/2026CompetitionRobot-Public.git
254-2025|https://github.com/Team254/FRC-2025-Public.git
REPOSITORIES
)
```

Windows PowerShell：

```powershell
$projectRoot = (git rev-parse --show-toplevel).Trim()
if ($LASTEXITCODE -ne 0) { throw "请从项目根或任务 worktree 执行" }
$commonDir = (git rev-parse --path-format=absolute --git-common-dir).Trim()
if ($LASTEXITCODE -ne 0) { throw "无法定位主克隆" }
$mainCloneRoot = Split-Path -Parent $commonDir
$reposDir = Join-Path (Split-Path -Parent $mainCloneRoot) "research\repos"
New-Item -ItemType Directory -Force -Path $reposDir | Out-Null

$repositories = @(
    @{ Name = "1678-2025"; Url = "https://github.com/frc1678/C2025-Public.git" },
    @{ Name = "1678-2026"; Url = "https://github.com/frc1678/C2026-Public.git" },
    @{ Name = "2910-2025"; Url = "https://github.com/FRCTeam2910/2025CompetitionRobot-Public.git" },
    @{ Name = "2910-2026"; Url = "https://github.com/FRCTeam2910/2026CompetitionRobot-Public.git" },
    @{ Name = "254-2025"; Url = "https://github.com/Team254/FRC-2025-Public.git" }
)

foreach ($repository in $repositories) {
    $target = Join-Path $reposDir $repository.Name
    if (Test-Path $target) {
        $origin = git -C $target remote get-url origin
        if ($LASTEXITCODE -ne 0 -or $origin -ne $repository.Url) {
            throw "请先核对已有仓库的 origin：$target"
        }
    } else {
        git clone --depth 1 $repository.Url $target
        if ($LASTEXITCODE -ne 0) { throw "克隆失败：$target" }
    }
    Write-Host ($repository.Name + " commit:")
    git -C $target rev-parse HEAD
    if ($LASTEXITCODE -ne 0) { throw "无法读取 commit：$target" }
    git -C $target status --short
    if ($LASTEXITCODE -ne 0) { throw "无法读取状态：$target" }
}
```

确认输出包含五个仓库及各自的 commit。已有仓库保留自己的版本与修改；需要更新时另行明确，不把初始化当作同步最新版本。若 origin 是等价的 SSH 地址或不带 `.git` 的地址，先人工核对同一官方仓库，再执行缺失条目的 clone，不能直接删除已有目录。

## 4. 构建与运行

从原先的项目根执行，保持当前任务 worktree 的源码与产物对应。第 3 节保存的 `PROJECT_ROOT` / `$projectRoot` 是当前工作区，不是主克隆：

macOS / Linux：

```sh
cd "$PROJECT_ROOT"
./gradlew --version
./gradlew build
```

Windows PowerShell：

```powershell
Set-Location $projectRoot
.\gradlew.bat --version
.\gradlew.bat build
```

确认 Wrapper 的 JVM 是 25，构建成功并查看测试结果。首次下载依赖较慢；失败时保留第一条错误，按环境指南处理，不能把下载或 JNI 错误当作代码已通过。

安装对应系统的 FIRST DS 后启动交互仿真：

```sh
./gradlew run -Dfrc.sim.pose=0,0,0
```

Windows PowerShell 用：

```powershell
.\gradlew.bat run "-Dfrc.sim.pose=0,0,0"
```

`run` 会持续运行；验收后 Ctrl+C 停止。DS 连接、自动选项、手柄和 AdvantageScope 操作见 [README](../../README.md)。没有手柄时记录遥控未验证，不影响普通构建测试。首次克隆完成不等于各平台或真实设备均已验收。

## 5. 生成与开发

初次搭建不自动重生成资产。生成常量或路径会改变持久文件，先按 [spec 流程](spec-driven-development.md)确认任务，再从当前工作区运行生成工具。

需要生成 CTRE 常量时安装 Python 3.9+，然后：

```sh
cd "$PROJECT_ROOT"
python3 --version
python3 scripts/generate_swerve.py
```

Windows PowerShell：

```powershell
Set-Location $projectRoot
py -3 --version
py -3 scripts\generate_swerve.py
```

脚本自动下载官方 corvus `26.70.0`；已有二进制时用 `--corvus` 加它的实际路径，带空格的路径加引号。制作路线用官方 Choreo 打开 `src/main/deploy/choreo/6766-A.chor`，调整模型、求解并导出 `.traj`，不能用自写脚本模拟生成。

后续任务按 [Git 规范](git-workflow.md)建任务分支或 worktree，按 [调研指南](research.md)使用参考源码。主克隆外的研究目录由所有 worktree 共用，构建和生成仍留在当前任务工作区。
