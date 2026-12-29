#!/bin/bash
# 从脚本所属工程启动工作台。只为当前进程和它调用的 Wrapper 选择 JDK。
set -u
unset CDPATH

fail() {
    printf '\n%s\n' "$1" >&2
    if [[ -t 0 ]]; then
        read -r -p '按回车关闭。' _
    fi
    exit 1
}

[[ -t 0 && -t 1 ]] || fail '需要交互终端。请用 macOS 终端或 Windows Git Bash 打开 Launcher.sh。'
cd -P -- "$(dirname -- "$0")" || fail '找不到工作台目录。'
[[ ${PWD##*/} == launcher ]] || fail '请打开工程 launcher 目录里的 Launcher.sh。'
cd -P .. || fail '找不到工作台所在的工程。'

preferences=.wpilib/wpilib_preferences.json
for file in settings.gradle build.gradle "$preferences" gradle/wrapper/gradle-wrapper.{jar,properties} launcher/lib/launcher.jar; do
    [[ -f "$file" ]] || fail "工程缺少 ${file}，请重新获取完整的项目。"
done

launch=(java --enable-native-access=ALL-UNNAMED -jar launcher/lib/launcher.jar)
case "$(uname -s)" in
    Darwin)
        [[ -x gradlew ]] || fail '缺少可执行的 gradlew，请用 Git 重新获取工程。'
        year=$(plutil -extract projectYear raw "$preferences") || fail "请检查 $preferences 中的 projectYear。"
        wpilib="$HOME/.wpilib"
        arch=aarch64
        PATH="$PATH:/opt/homebrew/bin:/usr/local/bin:/Applications/CMake.app/Contents/bin"
        ;;
    MINGW*|MSYS*)
        [[ -f gradlew.bat ]] || fail '工程缺少 gradlew.bat，请用 Git 重新获取工程。'
        year=$(powershell.exe -NoProfile -NonInteractive -Command \
            '(Get-Content -Raw .wpilib/wpilib_preferences.json | ConvertFrom-Json).projectYear')
        year=${year%$'\r'}
        wpilib="$(cygpath -u "${PUBLIC:-C:/Users/Public}")/wpilib"
        arch=amd64
        # MinTTY 的伪终端可能只给原生 Java 一对管道。用 Git Bash 的控制台桥接。
        if [[ $(tty) == /dev/pty* ]] && command -v winpty >/dev/null; then
            launch=(winpty "${launch[@]}")
        fi
        ;;
    *)
        fail '请在 Apple Silicon Mac 或 Windows x64 的 Git Bash 中打开工作台。'
        ;;
esac
[[ $year =~ ^[a-zA-Z0-9_.-]+$ ]] || fail "请检查 $preferences 中的 projectYear。"

# 从 JVM 自报的目录取 javac，兼容 PATH 中的符号链接和系统 Java 入口。
find_jdk() {
    local candidate home
    for candidate in "$wpilib/$year/jdk/bin/java" "${JAVA_HOME:+$JAVA_HOME/bin/java}" "$(type -P java)"; do
        [[ -n "$candidate" ]] || continue
        if [[ $arch == amd64 ]]; then
            candidate=$(cygpath -u "$candidate")
        fi
        [[ -x "$candidate" ]] || continue
        home=$("$candidate" -XshowSettings:properties -version 2>&1 | tr -d '\r' | awk -v arch="$arch" '
            $1 == "java.home" { sub(/^[^=]*= /, ""); home = $0 }
            $1 == "java.specification.version" { version = $3 }
            $1 == "os.arch" { cpu = $3 }
            END { if (version == 25 && cpu == arch) print home }')
        [[ -n "$home" ]] || continue
        if [[ $arch == amd64 ]]; then
            home=$(cygpath -u "$home")
        fi
        if [[ -x "$home/bin/javac" ]]; then
            export JAVA_HOME="$home"
            export PATH="$home/bin:$PATH"
            if [[ $arch == amd64 ]]; then
                JAVA_HOME=$(cygpath -w "$home")
            fi
            return 0
        fi
    done
    return 1
}

find_jdk || fail "找不到完整的 JDK 25 ($arch)。请按 docs/guidance/workspace-setup.md 安装 WPILib $year 后重开。"

saved=$(stty -g) || fail '无法读取终端设置，请用系统终端或 Git Bash 打开。'
trap 'stty "$saved"' EXIT
"${launch[@]}"
status=$?
if (( status != 0 )); then
    stty "$saved"
    fail "工作台已退出（${status}），请按上方提示处理。"
fi
