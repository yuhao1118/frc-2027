#!/usr/bin/env python3
"""Check Chinese file headers and top-level type imports without third-party dependencies."""

from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
CHINESE = re.compile(r"[\u4e00-\u9fff]")
NON_CODE = re.compile(
    r'"""[\s\S]*?"""|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|//[^\n]*|/\*[\s\S]*?\*/'
)
QUALIFIED_TYPE = re.compile(r"\b(?:[a-z][A-Za-z0-9_]*\.){2,}[A-Z][A-Za-z0-9_]*")


def violations(text):
    header = []
    for line in text.splitlines():
        if not line.startswith("//"):
            break
        header.append(line)
    errors = []
    if not 2 <= len(header) <= 3 or not all(CHINESE.search(line) for line in header):
        errors.append("文件开头需要 2–3 行中文职责说明")

    # 保留换行以准确报告正文位置；字符串中的配置键不属于类型引用。
    code = NON_CODE.sub(lambda match: "\n" * match[0].count("\n"), text)
    for line_number, line in enumerate(code.splitlines(), 1):
        if re.match(r"^\s*(?:package|import)\s", line):
            continue
        for match in QUALIFIED_TYPE.finditer(line):
            errors.append(f"第 {line_number} 行类型 {match[0]} 应在顶层 import")
    return errors


def main():
    paths = sorted((ROOT / "src").rglob("*.java"))
    if not paths:
        raise ValueError("No Java sources found")
    errors = [
        f"{path.relative_to(ROOT)}: {error}"
        for path in paths
        for error in violations(path.read_text())
    ]
    if errors:
        raise ValueError("\n".join(errors))
    print(f"PASS: {len(paths)} Java files; Chinese headers and top-level imports")


if __name__ == "__main__":
    main()
