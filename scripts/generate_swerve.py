#!/usr/bin/env python3
"""调用官方 corvus，集成 A/B 底盘常量与原生设备类型。

只调整源码包名和 Commands 资源边界，不生成第二份仿真参数。
生成后人工标定 TunerConstants 的增益；再生成会覆盖标定值，必须 review 核对/恢复。
"""

import argparse
import platform
from pathlib import Path
import re
import subprocess
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
VERSION = "27.0.0"


def host_target():
    system = platform.system()
    if system == "Linux":
        linux_targets = {"arm64": "linuxarm64", "aarch64": "linuxarm64"}
        return linux_targets.get(platform.machine().lower(), "linuxx86-64")
    targets = {"Darwin": "macosuniversal", "Windows": "windowsx86-64"}
    if system not in targets:
        raise SystemExit(f"Unsupported generator host platform: {system}")
    return targets[system]


def prepare_corvus(binary_override):
    target = host_target()
    suffix = {"windowsx86-64": ".exe"}.get(target, "")
    filename = f"corvus-{VERSION}-{target}{suffix}"
    url = f"https://redist.ctr-electronics.com/tools/corvus/{VERSION}/{filename}"
    binary = binary_override or ROOT / ".tools" / filename
    if not binary.exists():
        binary.parent.mkdir(parents=True, exist_ok=True)
        urllib.request.urlretrieve(url, binary)
    binary.chmod(binary.stat().st_mode | 0o111)
    return binary


def integrate_ctre(generated, class_name):
    # Keep only the constants + native CTRE subclass. Drive owns the drivetrain resource in Commands v3.
    generated = generated.replace("import first.robot.mechanisms.CommandSwerveDrivetrain;\n", "")
    generated = re.sub(
        r"    /\*\*\n     \* Creates a CommandSwerveDrivetrain instance\..*?\n    }\n",
        "",
        generated,
        count=1,
        flags=re.S,
    )
    header = (
        "// CTRE 官方生成的底盘常量与原生设备类型，保留厂商控制实现。\n"
        "// 由 scripts/generate_swerve.py 集成生成：官方生成结构不手改，标定增益允许人工二次标定。\n"
        "// 再生成会覆盖人工标定值，重生成后必须 review 核对/恢复已确认的增益数值。\n"
    )
    generated = generated.replace("package first.robot.generated;", "package frc.robot.generated;")
    return header + generated.replace("class TunerConstants", f"class {class_name}")


def main(binary_override):
    binary = prepare_corvus(binary_override)
    out = ROOT / "src/main/java/frc/robot/generated"
    out.mkdir(parents=True, exist_ok=True)
    gen_dir = ROOT / "generation/ctre"
    for input_name, class_name in (
        ("swerve.json", "TunerConstants6766"),
        ("swerve-b.json", "TunerConstants12429"),
    ):
        source = gen_dir / input_name
        raw = source.with_name(f"{class_name}.java.raw")
        subprocess.run([str(binary), "swerve", "java-cmd3", "-i", str(source), "-o", str(raw)], check=True)
        (out / f"{class_name}.java").write_text(integrate_ctre(raw.read_text(), class_name))
    print("Generated official CTRE constants for CombatA/CombatB")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--corvus", type=Path, help="Use an already downloaded official binary")
    main(parser.parse_args().corvus)
