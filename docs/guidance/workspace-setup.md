# 工作区搭建

只想用工作台练车或编译，先看[首次打开工作台](#首次打开工作台)。

**项目 setup 默认按完整工作站搭建**，包括下表各步。以[工作站工具清单](environment.md#41-完整工作站)为准，逐项检查、补装缺项并记录结果。**只编译**时核对[编译必需项](environment.md#1-编译必需项)，进入项目根运行 `./gradlew :compileJava`（Windows 用 `.\gradlew.bat :compileJava`）即可；完整 `build` 含物理测试，需先准备[桌面物理库](#桌面物理库)的 C 工具链。修复单项工具时直接进入对应步骤。

| 步骤 | 操作 | 完成条件 |
| --- | --- | --- |
| 1 | 安装编译环境和完整工作站工具，含 [ascope CLI](#ascope-cli) | Java / javac 版本正确，本地 Maven 依赖可用，CLI 自检找到桌面端 |
| 2 | 克隆本项目，或进入已有克隆 / worktree | 当前目录是要构建和开发的项目根 |
| 3 | 定位主克隆，初始化 `research/repos/` 中的五份源码 | 每个仓库来源正确，能读出 commit；已有目录得到复用 |
| 4 | 构建、无人值守场景和人工入口 | 分别记录测试、场景结果、扩展加载及 DS 实际连接 |
| 5 | 创建项目外 CPython 3.12 venv 装数据读取 SDK，读 NT 与 `.wpilog`；核实标准 SSH/SFTP 与实车日志连接 | `from wpilog import DataLogReader` 可导入；能订阅 NT、读日志时段；客户端可用、连接条件记录 |
| 6 | 复核工具清单和各项验证结果 | 报告缺项，生成工具仅核对安装，实际生成另按开发任务执行 |

## 1. 安装环境

安装方式、版本、平台限制及官方链接见 [环境与依赖](environment.md)。先检查现有工具，复用满足要求的版本。完整搭建时，桌面工具与 CLI 都要核实。依赖项目文件的检查在进入项目后完成。

以下是当前 Maven 搜索目录旁的 JDK 示例；如果 JDK 安装在别处，改用自己的实际位置。不要把 macOS 路径复制到 Linux。

macOS：

```sh
export JAVA_HOME="$HOME/.wpilib/2027/jdk"
export PATH="$JAVA_HOME/bin:$PATH"
java -version
javac -version
git --version
```

Linux（默认 XDG 目录；使用自定义 XDG 绝对路径时相应调整）：

```sh
export JAVA_HOME="$HOME/.local/share/wpilib/2027/jdk"
export PATH="$JAVA_HOME/bin:$PATH"
java -version
javac -version
git --version
```

Windows PowerShell（默认公共安装目录，实际安装位置不同时调整）：

```powershell
$env:JAVA_HOME = "C:\Users\Public\wpilib\2027\jdk"
$env:PATH = "$env:JAVA_HOME\bin;$env:PATH"
java -version
javac -version
git --version
```

确认 Java / javac 输出 25，再继续。上述设置只影响当前终端；要长期生效，在自己的 shell 配置或系统环境设置中保存同样的值。

### ascope CLI

项目 setup 必须同时具备 AdvantageScope 桌面应用和全局安装的 [ascope CLI](https://github.com/yuhao1118/ascope#安装)。仅安装桌面端或临时用 `npx` 运行一次都不满足要求。按[工具清单](environment.md#41-完整工作站)安装桌面端，压缩包要完整解压。若缺少 Node 和 npm，先安装带 npm 的 [Node.js](https://nodejs.org/)。在开发用终端检查 `ascope --version`。在 CLI 对应的 Node 环境用 `npm list --global ascope --depth=0` 核对全局包。已安装且可用时直接做自检。

缺少 CLI 时先查发布包要求，确认当前 Node 满足 `engines.node` 后再全局安装。查询已装版本时把版本号带入包名，例如 `npm view ascope@0.1.1 engines.node`。已有版本管理器时可切换到兼容版本，不必修改其他项目的默认 Node。

```sh
node --version
npm --version
npm view ascope version engines.node
```

```sh
npm install --global ascope
```

安装后核实全局包，再在日常使用的新终端中运行以下自检，避免只在临时切换的 Node 环境中可用。

```sh
ascope --version
ascope doctor --json
```

- 记录 CLI 版本。自检应有 `ok: true`、兼容的 `data.node` 和实际桌面端路径 `data.app`。`data.running: false` 仅表示会话尚未运行，不能据此判定缺装或已连上仿真。
- 找不到命令时检查当前 Node 对应的 npm 全局目录和 PATH。可用 `command -v ascope` 或 PowerShell 的 `Get-Command ascope` 定位入口。切换过 Node 时，以自检实际使用的运行时为准。
- 找不到应用时检查安装与解压路径，可用 `ascope doctor --app "实际应用路径" --json` 复核。若必须指定路径，后续启动也传 `--app` 或设置 `ASCOPE_APP`。自检失败记录具体缺项，不能宣布完整工作站就绪。
- 无需给机器人仓库添加 npm 依赖或另外安装 Skill。图形观测见[布局与数据源](../../dashboards/advantagescope/README.md#命令行观测)。

## 2. 克隆项目

从团队取得项目仓库地址并替换下面的 `PROJECT_URL` / `$projectUrl`。已克隆项目的读者直接进入项目根或任务 worktree，不重复 clone。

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

### 首次打开工作台

1. 安装[编译必需项](environment.md#1-编译必需项)中的 Git、WPILib 和完整 JDK 25。练车或运行「构建与测试」还需 [CMake 和 C 编译工具](#桌面物理库)。工作台随工程提供，无需另装 Gradle 或编译启动器。
2. [克隆项目](#2-克隆项目)后，在工程根目录双击 **[Launcher.sh](../../Launcher.sh)**。保留脚本和工程目录结构，只运行来自可信仓库的脚本。首次运行请联网，等待 Gradle 下载依赖并编译。
3. 看到「本地仿真」后试用方向键切换选项，再按 [README 中的按键说明](../../README.md#双击打开工作台)操作。若只打开编辑器或空白终端，按下表选择打开方式。

| 平台 | 打开方式 |
| --- | --- |
| Windows 11 x64 | 安装 Git for Windows 时保留用 Bash 打开 `.sh` 的选项。若关联缺失，右键 `Launcher.sh`，选择「打开方式」→ Git Bash |
| Apple Silicon Mac | 在 Finder 中右键 `Launcher.sh`，选择「打开方式」→「终端」。只对这份文件选择，不必更改所有 `.sh` 的默认应用。若提示没有执行权限，请导师检查 Git 克隆时是否保留了脚本的执行权限 |

若系统拦截脚本或方向键无响应，保留错误信息和终端名称交给导师核查，不要关闭系统保护。若提示缺少启动器包或 Wrapper，请检查克隆是否完整。若找不到 JDK 25，请核对[安装目录](#1-安装环境)中是否同时有 `java` 和 `javac`。脚本优先查找 WPILib 自带的 JDK，再查 `JAVA_HOME` 和 `PATH`。在其他终端里临时设置的变量对双击启动不生效。

## 3. 初始化研究源码

这是首次工作区初始化的必做步骤。研究源码用于 [技术调研](research.md)，不进入本项目构建 classpath，也不自动构建或部署参考队伍的机器人代码。

```text
工作目录/
├── frc-2027/                       主克隆
├── frc-2027-example-task/           开发新任务时创建的独立 worktree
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

## 4. 构建与仿真

先确认下方[桌面物理库](#桌面物理库)所需的 CMake 和编译工具已安装，再从原先的项目根执行，保持当前任务 worktree 的源码与产物对应。第 3 节保存的 `PROJECT_ROOT` / `$projectRoot` 是当前工作区，不是主克隆：

macOS / Linux：

```sh
cd "$PROJECT_ROOT"
./gradlew --version
./gradlew build simChecks
```

Windows PowerShell：

```powershell
Set-Location $projectRoot
.\gradlew.bat --version
.\gradlew.bat build simChecks
```

确认 Wrapper 的 JVM 是 25，构建成功并查看普通测试、仿真库测试和驾驶站输入检查结果。`simChecks` 不启动整车；下一节再独立检查整车动作。首次下载依赖较慢；失败时保留第一条错误，按环境指南处理，不能把下载或 JNI 错误当作代码已通过。`./gradlew build` 会把 DS 仿真扩展 JNI 提取到 `build/jni/release/`（macOS/Linux）或 `build\jni\release\`（Windows）。

### 桌面物理库

机器人编译与 REPLAY 不加载 MuJoCo。运行物理测试和全量构建前，确认 `./gradlew --version` 的 JVM 为 25，`cmake --version` 至少 3.24。macOS arm64 用 Xcode Command Line Tools 和 CMake。Linux x86_64 安装 CMake、gcc 和 make。Windows x64 构建入口供 Visual Studio 的 C++ 桌面工具与 CMake 使用，未经本机验证的平台见验收报告。

运行 `./gradlew :simulation:test`。首次构建由 CMake 取固定版本的上游二进制、头文件和许可说明，在 `simulation/core/build/mujoco` 下构建 JNI。无需全局安装 MuJoCo 或执行 Python。换平台、JDK 或 C 工具链后运行 `./gradlew :simulation:clean :simulation:test` 重新配置，清理后再次构建需联网。首次下载失败时检查终端中的平台、下载地址和编译器诊断。

### 4.1 核实仿真和输入

1. 在任务工作区跑 `./gradlew simAcceptance -Pscenario=elevator`，Windows 用 `.\gradlew.bat simAcceptance -Pscenario=elevator`。确认进程自行退出、终端给出判定和源日志。第 5 节可用这份日志验证本机读取。遇到失败按[验收操作](acceptance.md)区分环境、输入和动作。
2. 完整搭建另按[真手柄与本机 DS](acceptance.md#用真手柄和本机-first-ds)启动交互仿真。由人确认 FIRST DS 连接、端口与操作，结束后禁用并停止。GradleRIO 选择当前平台的 `ds_socket` 动态库，无需把 `HALSIM_EXTENSIONS` 写进终端配置。没有外设时可独立核实 DS 连接和 [SimGUI](acceptance.md#用键盘和-simgui)。
3. 分开记录自主场景、扩展加载、DS 连接和实际按键。缺少人员、显示环境或手柄时继续后续独立项目，标出尚未验证的步骤。自主场景通过不能代替完整工作站的必装工具自检。

## 5. 读数据：NT、WPILOG 与实车日志

新电脑搭建确认能仿真并读数据。读数据用项目外 CPython 3.12 venv（系统 Python 3.9 不满足 SDK 要求）。先用一个显式目录变量创建并装包，四个包跟随项目 WPILib 2027（`--pre` 安装，版本与安装语法见 [环境与依赖](environment.md)）：

macOS / Linux：

```sh
# 项目外一个显式目录（路径自选，不放项目内）
AGENT_VENV="$HOME/frc-agent-venv"
python3.12 -m venv "$AGENT_VENV"
"$AGENT_VENV/bin/python" -m pip install --pre -r scripts/requirements-agent.txt
"$AGENT_VENV/bin/python" -c "from wpilog import DataLogReader; print('ok')"
```

Windows PowerShell：

```powershell
$agentVenv = Join-Path $env:USERPROFILE "frc-agent-venv"
py -3.12 -m venv $agentVenv
& "$agentVenv\Scripts\python.exe" -m pip install --pre -r scripts\requirements-agent.txt
& "$agentVenv\Scripts\python.exe" -c "from wpilog import DataLogReader; print('ok')"
```

### 5.1 读 NT 实时字段

`pyntcore` 包提供的是 `ntcore` 模块（`import ntcore`，不是 `import pyntcore`），2027 API 为 snake_case。

读 NT 须先有一个正在发布 NT4 的 SIM（`./gradlew run` 起 SIM），NT 路径带 `/AdvantageKit/` 前缀（见 [日志契约](../reference/logging.md)）。

下面用项目外 venv 的解释器以 `-I` 运行，订阅一个 `Pose2d` struct 字段并带时间戳与就绪检查做有界采样。几何类型从 `wpimath` 顶层导入（无 `wpimath.geometry` 模块），struct 用官方 `wpiutil.wpistruct` 解码：

```python
import time
import ntcore
from wpimath import Pose2d

inst = ntcore.NetworkTableInstance.get_default()
inst.set_server("localhost", ntcore.NetworkTableInstance.DEFAULT_PORT)
inst.start_client("agent-observe")

# NT 路径 /AdvantageKit/RealOutputs/<字段>；写盘 .wpilog 时去掉 /AdvantageKit 前缀。
# Pose2d 是 struct，用 get_struct_topic 拿官方 struct 订阅。
sub = inst.get_struct_topic(
    "/AdvantageKit/RealOutputs/RobotState/Pose/FusedPose", Pose2d
).subscribe(Pose2d())

try:
    # 等到字段存在再采，避免读到占位默认值
    deadline = time.monotonic() + 5.0
    while not sub.exists() and time.monotonic() < deadline:
        time.sleep(0.05)

    # 有界采样：最多取 N 个、最多等 T 秒。
    # get_atomic 取一次原子读，sample.time 和 sample.value 来自同一次读；
    # 只有 sample.time != 0 才记数据（time==0 是尚未发布的占位默认值）。
    samples = []
    end = time.monotonic() + 2.0
    while len(samples) < 200 and time.monotonic() < end:
        sample = sub.get_atomic()
        if sample.time != 0:
            samples.append((sample.time, sample.value))
        time.sleep(0.02)

    if not samples:
        print("字段未就绪：未读到已发布数据，不可称通过")
    else:
        p = samples[-1][1]  # Pose2d：x/y 是属性，rotation().radians() 取弧度
        print("type=Pose2d count=", len(samples),
              "last x=%.3fm y=%.3fm rot=%.4frad" % (p.x, p.y, p.rotation().radians()))
finally:
    sub.close()
    inst.stop_client()
```

把上例保存为项目外文件（如 `read_nt.py`），用 venv 解释器以 `-I` 运行：

```sh
# macOS / Linux（先 ./gradlew run 起 SIM 发布 NT4）
$AGENT_VENV/bin/python -I /path/to/read_nt.py
```

```powershell
# Windows
& "$agentVenv\Scripts\python.exe" -I C:\path\to\read_nt.py
```

标量字段用 `get_double_topic(path).subscribe(0.0)` / `get_string_topic(path).subscribe("")`，布尔/数值数组用对应 `get_boolean_array_topic` / `get_double_array_topic`；`Pose3d[]` 用 `get_struct_array_topic(path, Pose3d).subscribe(())`。

原始字节用 `get_raw_topic(path).subscribe("struct:Pose2d", b"")`——`RawTopic.subscribe` 必须传 `type_string` 和 `default_value` 两参，`type_string` 选实际 struct 类型，不能只传 `b""`。

`get_topic_info` 列当前 topic 元数据。NT 时间戳是纳秒且非墙钟 epoch，按相对差算经过时间。

### 5.2 读 `.wpilog`（DataLogReader）

查字段、取时序、做统计或比较回放结果，直接用仓库的 `scripts/wpilog_query.py`，不用写临时代码。时间用秒表示，与 AdvantageScope 显示的一致。

| 子命令 | 用途 | 示例 |
| --- | --- | --- |
| `matches` | [按 FMS 场次查版本和时段](#按场次找比赛日志) | `matches logs --match Q12` |
| `fields` | 列出字段、类型、样本数和日志的起止时间 | `fields LOG --match Pathfinding` |
| `values` | 把字段按时间合成一张表，加 `--out` 导出 CSV | `values LOG --field /RealOutputs/Pathfinding/Result --out result.csv` |
| `stats` | 数值的分布，或各状态持续的时长 | `stats LOG --field /RealOutputs/Drive/Request` |
| `where` | 找出满足条件的时段 | `where LOG --cond "/DriverStation/Enabled == true"` |
| `events` | 展开调度器的命令事件 | `events LOG` |
| `replay-compare` | 比较回放日志中改代码前后的两份输出 | `replay-compare LOG_replayed.wpilog` |

用项目外 venv 的解释器以 `-I` 运行。例如查单点 Auto，把 `LOG` 设为 `./gradlew simAcceptance -Pscenario=pathfind-auto` 输出的 `source.wpilog` 完整路径。

```sh
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py fields "$LOG" --match Pathfinding
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py stats "$LOG" --field /RealOutputs/Pathfinding/Result
```

终端最多显示 20 行并注明是否截断，加 `--out 文件.csv` 导出完整结果。字段路径可以是字段名，也可以指向 struct 或数组的成员，如 `/RealOutputs/RobotState/Pose/FusedPose.translation.x`、`/Drive/State/DriveVolts[0]`。

脚本覆盖不了的分析再写临时代码：`from wpilog import DataLogReader`（`robotpy-wpilog` 提供）读源日志或回放日志。先遍历一遍建「entry id → (name, type)」映射（start/finish 控制记录），再按字段名过滤数据记录。

struct 类型用官方 `wpiutil.wpistruct.unpack` / `unpack_array` 解码，不手写字节布局：

```python
import sys
from wpilog import DataLogReader
from wpimath import Pose2d, Pose3d
from wpiutil import wpistruct

reader = DataLogReader(sys.argv[1])
assert reader.is_valid(), "日志无效"
print("version=", hex(reader.get_version()))

entry = {}  # entry id -> (name, type)
first_ts = None
for rec in reader:
    if rec.is_start():
        sd = rec.get_start_data()  # name/entry/type 是属性，不是方法
        entry[sd.entry] = (sd.name, sd.type)
    elif rec.is_finish():
        entry.pop(rec.get_finish_entry(), None)
    elif not rec.is_control():
        name, typ = entry.get(rec.get_entry(), (None, None))
        if name != "/RealOutputs/Simulation/GroundTruth":
            continue
        ts_ns = rec.get_timestamp()  # 纳秒（非墙钟 epoch，按相对差算经过时间）
        first_ts = ts_ns if first_ts is None else first_ts
        if typ == "struct:Pose2d":
            pose = wpistruct.unpack(Pose2d, rec.get_raw())  # 官方 struct 解码
            elapsed_s = (ts_ns - first_ts) / 1e9
            print(f"t+{elapsed_s:.3f}s  GroundTruth x={pose.x:.3f}m y={pose.y:.3f}m rot={pose.rotation().radians():.4f}rad")
```

把上例保存为项目外文件（如 `read_wpilog.py`），用 venv 解释器以 `-I` 运行，日志路径作为参数传入：

```sh
# macOS / Linux
"$AGENT_VENV/bin/python" -I /path/to/read_wpilog.py "$LOG"
```

```powershell
# Windows
& "$agentVenv\Scripts\python.exe" -I C:\path\to\read_wpilog.py "$LOG"
```

- 源日志：`/RealOutputs/<字段>` 为保留的源输出，`/Drive/State/...`、`/Vision/...` 等为原始输入（`Logger.processInputs` 记录，供回放恢复）。
- 回放日志（`_replayed`）：`/RealOutputs/` 仍是保留的源输出，原始输入仍在 `/Drive/State`、`/Vision/Frames` 等由 `processInputs` 恢复；`/ReplayOutputs/` 是重算的输出。
  回放日志保留源日志的 `/RealMetadata/` 与新增 `/ReplayMetadata/`，同名字段可一一对应。
- `struct:Pose3d[]` 用 `wpistruct.unpack_array(Pose3d, rec.get_raw())`；`get_double()`/`get_string()`/`get_double_array()` 对应标量与数组类型。

临时脚本用 `-I` 运行，缓存放项目外，原始日志和临时素材放被忽略的 `logs/` 或 `.trae/`。报告使用的 AdvantageScope 截图按[带图验收报告](acceptance.md#带图验收报告)入库。遇到重复使用、跨任务有价值的操作，按仓库流程沉淀到 `scripts/`，写清参数、输入、输出和用途；不预设固定包装脚本。观测流程见 [frc-observe](../../.agents/skills/frc-observe/SKILL.md)。

### 5.3 实车日志连接条件与首次核实

首次配置实车日志获取（连接信息见 [环境与依赖](environment.md#43-实车日志连接条件)）。先核实标准 OpenSSH/SFTP 客户端：`ssh -V` 查 SSH 版本，`command -v sftp`（Windows PowerShell 用 `Get-Command sftp`）查 sftp 路径——`sftp` 没有 `-V` 选项。缺少时按系统标准安装方式补齐。

| 步骤 | 操作 | 完成条件 |
| --- | --- | --- |
| 1 | 核实标准 OpenSSH/SFTP 客户端可用 | `ssh -V`、`command -v sftp` 正常；缺少按系统标准方式补齐 |
| 2 | 确认实车主机/账号/端口/日志目录 | 默认 `systemcore@robot.local:22`，日志 `/home/systemcore/logs` 或 USB `/u/logs`；按本机实际可达核对 |
| 3 | 确认本机已配置非交互认证 | SSH 配置只保存主机/账号/端口和密钥路径，不存密码；无授权真实端点时不访问真机 |
| 4 | 首次核实（有授权端点时） | `sftp systemcore@robot.local` 能 `cd`/`ls -lt`/`get`；不可达时记录未验证 |

非交互取日志用 `sftp -b <项目外临时批处理文件> systemcore@robot.local`。批处理内容为 `cd <日志目录>`、`ls -lt`、`get <目标>.wpilog <本地路径>`。临时批处理用完即弃，下载的比赛原件留在被忽略的 `logs/`。

也可用 AdvantageScope `File → Download Logs`（偏好设置配好机器人地址和日志目录）。`sftp://` URL 不是 DataLogReader 直接可读文件，先下载到本地再读。匹配运行与版本对应见 [frc-observe](../../.agents/skills/frc-observe/SKILL.md)。

### 按场次找比赛日志

学生说「上一场资格赛 Q12 有问题」时，先查已有原件。缺文件且已获目标车访问授权时，按上节列出远端候选。文件可能改名，连同相邻时间的文件一起下载到本次独立目录，如 `logs/6766-CNGU2/day1/`，不覆盖同名原件。下载期间若远端改名或仍在增长，重新列目录，等写完再取完整文件。

沿用上面的 `AGENT_VENV`。`matches` 接受一个或多个本地文件或目录，递归读取目录中的 `.wpilog`。不加筛选可列出其中各场。

```sh
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py matches logs/6766-CNGU2 --match Q12
```

1. 对照[场次和版本字段](../reference/logging.md#比赛场次与构建版本)核实队号、赛名、站位与源 SHA。先保留所有 `ReplayNumber`，明确要看第一次重赛时才加 `--replay 1`。多份同号记录可能来自不同比赛、重启或重赛。未确定时列出候选和缺失线索。
2. 选 `Enabled=True` 的相关行，把 `log`、`start_s`、`end_s` 代入下面的命令。示例时间和文件名只演示用法。检查使能前后的故障时可适当扩大窗口。

```sh
LOG="logs/6766-CNGU2/day1/source.wpilog"
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py events "$LOG" --start 41.2 --end 56.2
```

3. 若要跨文件判断哪次更晚，取各自使能起点附近一小段。终端会压缩浮点数精度，导出 CSV 保留完整时间。只比较 `EpochTimeValid=True` 的时间戳。

```sh
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py values "$LOG" --start 41.2 --end 41.3 \
  --field /SystemStats/EpochTime --field /SystemStats/EpochTimeValid --out logs/q12-clock.csv
```

`matches` 中的 `?` 表示缺值。输出超过 20 行可用 `--out logs/q12.csv` 看全表。没有命中或文件读取失败时，用 `fields "$LOG" --match DriverStation` 和 `values` 检查字段与连接，再扩大候选范围。无法证实 FMS 场次时保留缺口。

## 6. 生成与开发

完整搭建收尾时，按[环境与依赖](environment.md#4-工具分类)逐项报告版本或来源、验证结果、缺项和原因。区分本机工具可用、实际构建、自主验收、交互仿真、读数和授权实车传输。平台或端点受限时继续独立项目，未验证项单列。

初次搭建不自动重生成资产。生成常量或路径会改变持久文件，先按 [spec 流程](spec-driven-development.md)确认任务，再从当前工作区运行生成工具。

需要生成 CTRE 常量时，先按[子系统设备文档要求](../../src/main/java/frc/robot/subsystems/AGENTS.md#设备相关文档)完整阅读所需文档，再从原项目根执行以下命令。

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

脚本自动下载官方 corvus。已有二进制时用 `--corvus` 加它的实际路径，带空格的路径加引号。练习任务和地图按[部署说明](../../src/main/deploy/README.md)维护。

后续开发按 [Git 规范](git-workflow.md#spec-与分支的关系)准备任务工作区，按 [调研指南](research.md)使用参考源码。主克隆外的研究目录由所有 worktree 共用，构建和生成仍留在当前任务工作区。
