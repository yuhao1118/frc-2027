#!/usr/bin/env python3
"""Inspect the offline archive's native ELF architecture and shared-library dependency closure."""

import io
import argparse
import json
import zipfile
from pathlib import Path
from elftools.elf.elffile import ELFFile

ROOT = Path(__file__).resolve().parents[1]


def library_info(content, artifact, name):
    elf = ELFFile(io.BytesIO(content))
    if elf["e_machine"] != "EM_AARCH64":
        raise ValueError(f"{artifact}: {name} has architecture {elf['e_machine']}")
    needed = []
    for segment in elf.iter_segments():
        if segment["p_type"] == "PT_DYNAMIC":
            needed.extend(
                tag.needed for tag in segment.iter_tags() if tag.entry.d_tag == "DT_NEEDED"
            )
    return {"artifact": artifact, "machine": elf["e_machine"], "needed": needed}


def read_native_libraries(content, artifact):
    libraries = {}
    with zipfile.ZipFile(io.BytesIO(content)) as native:
        for name in native.namelist():
            if ".so" not in name or name.endswith("/"):
                continue
            content = native.read(name)
            if content[:4] == b"\x7fELF":
                libraries[Path(name).name] = library_info(content, artifact, name)
    return libraries


def inspect_archive(archive):
    libraries = {}
    with zipfile.ZipFile(archive) as package:
        names = package.namelist()
        if "deploy/robots.json" not in names:
            raise ValueError("SystemCore archive is missing deploy/robots.json")
        if not any(name.startswith("java/") and name.endswith(".jar") for name in names):
            raise ValueError("SystemCore archive is missing Java runtime JARs")
        for name in names:
            if name.startswith("native/") and name.endswith(".zip"):
                libraries.update(read_native_libraries(package.read(name), name))
    return libraries


def verify_required_libraries(libraries):
    required = ["wpihal", "CTRE_Phoenix6", "photontargeting", "opencv", "wpilibio"]
    for fragment in required:
        if not any(fragment.lower() in name.lower() for name in libraries):
            raise ValueError(f"SystemCore archive is missing required native library: {fragment}")


def main(archive):
    libraries = inspect_archive(archive)
    verify_required_libraries(libraries)
    external = sorted({n for v in libraries.values() for n in v["needed"] if n not in libraries})
    # SystemCore image supplies the Linux C/C++ runtime and platform libraries. Enumerate, don't hide.
    report = {
        "archive": str(archive.relative_to(ROOT)),
        "nativeLibraries": libraries,
        "requiredFromSystemCoreOS": external,
        "scope": "All bundled ELF libraries are AArch64; dependencies listed explicitly. OS-provided libraries and firmware require device acceptance.",
    }
    out = ROOT / "validation/systemcore.json"
    out.write_text(json.dumps(report, indent=2) + "\n")
    print(
        "PASS bundled SystemCore architecture:",
        len(libraries),
        "libraries; OS dependencies:",
        external,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "archive",
        nargs="?",
        type=Path,
        default=ROOT / "build/distributions/frc-2027-systemcore.zip",
    )
    main(parser.parse_args().archive)
