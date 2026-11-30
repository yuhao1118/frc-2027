"""Generate after audit artifacts without invoking the original audit main."""

import datetime
import hashlib
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("readability_counter", "/tmp/frc_readability_audit_20261130.py")
counter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(counter)
METRICS = counter.METRICS


def discover():
    return sorted(
        set(ROOT.glob("src/main/java/**/*.java"))
        | set(ROOT.glob("src/test/**/*.java"))
        | {
            path
            for base in ("tools", "scripts")
            for path in (ROOT / base).rglob("*")
            if path.is_file() and path.suffix in (".py", ".sh", ".js", ".ts", ".java")
        }
    )


def capture():
    baseline_paths = [OUT / "counts-before.json", OUT / "audit-before.md"]
    baseline_hashes = {path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in baseline_paths}
    before = json.loads(baseline_paths[0].read_text())
    included = []
    excluded = []
    for path in discover():
        relative = path.relative_to(ROOT)
        if any(part in {"generated", "vendor", "vendors", "node_modules", "__pycache__"} for part in relative.parts):
            excluded.append(str(relative))
            continue
        data = path.read_bytes()
        if path.suffix == ".java":
            counts, locations, methods, errors = counter.java_count(data)
            language = "Java"
        elif path.suffix == ".py":
            counts, locations, methods, errors = counter.python_count(data)
            language = "Python"
        else:
            raise ValueError("Unsupported language: " + str(relative))
        for method in methods:
            method["long"] = method["lines"] > 80
            method["complex"] = method["complexity_proxy"] >= 15 or method["branch_nesting"] >= 4
        counts["methods"] = len(methods)
        counts["long_methods"] = sum(method["long"] for method in methods)
        counts["complex_methods"] = sum(method["complex"] for method in methods)
        counts["long_or_complex_methods"] = sum(method["long"] or method["complex"] for method in methods)
        scope = "tools_scripts"
        if str(relative).startswith("src/main/"):
            scope = "production_java"
        elif str(relative).startswith("src/test/"):
            scope = "tests"
        included.append({
            "path": str(relative),
            "scope": scope,
            "language": language,
            "sha256": hashlib.sha256(data).hexdigest(),
            "lines": len(data.splitlines()),
            "counts": counts,
            "locations": dict(locations),
            "methods": methods,
            "parse_errors": errors,
        })
    changed = [file["path"] for file in included if hashlib.sha256((ROOT / file["path"]).read_bytes()).hexdigest() != file["sha256"]]
    if changed:
        raise RuntimeError("Source changed during capture: " + repr(changed))
    old = {file["path"]: file for file in before["files"]}
    groups = {}
    for scope in ("production_java", "tools_scripts", "tests"):
        files = [file for file in included if file["scope"] == scope]
        groups[scope] = {
            "files": len(files),
            "lines": sum(file["lines"] for file in files),
            **{key: sum(file["counts"][key] for file in files) for key in METRICS},
        }
    output = {
        "schema_version": 1,
        "captured_at": datetime.datetime.now().astimezone().isoformat(),
        "root": str(ROOT),
        "scope": "full_file",
        "parser": {**before["parser"], "python": counter.sys.version},
        "totals": {
            "files": len(included),
            "lines": sum(file["lines"] for file in included),
            **{key: sum(file["counts"][key] for file in included) for key in METRICS},
        },
        "groups": groups,
        "excluded": excluded,
        "files": included,
        "baseline_sha256": baseline_hashes,
        "comparison": {
            "added": [file["path"] for file in included if file["path"] not in old],
            "removed": sorted(set(old) - {file["path"] for file in included}),
            "changed": [file["path"] for file in included if file["path"] in old and file["sha256"] != old[file["path"]]["sha256"]],
        },
    }
    for path in baseline_paths:
        if hashlib.sha256(path.read_bytes()).hexdigest() != baseline_hashes[path.name]:
            raise RuntimeError("Baseline changed: " + str(path))
    (OUT / "counts-after.json").write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n")
    render_table(output, before)
    print(json.dumps({key: output[key] for key in ("captured_at", "totals", "groups", "comparison", "baseline_sha256")}, ensure_ascii=False, indent=2))


def render_table(output, before):
    lines = [
        "# 重构后逐文件统计",
        "",
        "本表由 `counts-after.json` 机械生成，使用与 before 相同的 Java AST / Python ast 口径；新增文件独立计入，不按差异行计数。",
        "",
        f"采样时间：`{output['captured_at']}`。共 {output['totals']['files']} 文件、{output['totals']['lines']} 物理行。生成 Java 排除，生成器自身计入。",
        "",
        "try 包括资源管理/finally；catch 包括 Python except；else 包括 else-if/elif 连接。长方法 >80 物理行；复杂方法为代理 >=15 或分支嵌套 >=4；并集去重。数字不是缺陷数或删除目标。",
        "",
        "## 1. 汇总对比",
        "",
        "| 指标 | before | after | 变化 |",
        "| --- | ---: | ---: | ---: |",
    ]
    labels = {"files": "文件", "lines": "物理行", "try": "try", "catch": "catch", "if": "if", "else": "else", "ternary": "三目", "methods": "方法", "long_methods": "长方法", "complex_methods": "复杂方法", "long_or_complex_methods": "长或复杂"}
    for key in ("files", "lines", *METRICS):
        value = output["totals"][key]
        old = before["totals"][key]
        lines.append(f"| {labels[key]} | {old} | {value} | {value - old:+d} |")
    names = {"production_java": "生产 Java", "tools_scripts": "Python 工具/脚本", "tests": "测试"}
    for index, scope in enumerate(names, 2):
        lines.extend([
            "",
            f"## {index}. {names[scope]}",
            "",
            "| 文件 | try | catch | if | else | 三目 | 方法 | 长 | 复杂 | 并集 |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ])
        for file in output["files"]:
            if file["scope"] != scope:
                continue
            marker = "（新增）" if file["path"] in output["comparison"]["added"] else ""
            lines.append("| `" + file["path"] + "`" + marker + " | " + " | ".join(str(file["counts"][key]) for key in METRICS) + " |")
    lines.extend([
        "",
        "## 5. 方法候选",
        "",
        "以下仅是阈值候选，不要求继续拆分必要校验或测试矩阵。",
        "",
        "| 文件 / 方法 | 行号 | 物理行 | 复杂度代理 | 嵌套 | 标记 |",
        "| --- | --- | ---: | ---: | ---: | --- |",
    ])
    for file in output["files"]:
        for method in file["methods"]:
            if not (method["long"] or method["complex"]):
                continue
            flags = []
            if method["long"]:
                flags.append("长")
            if method["complex"]:
                flags.append("复杂")
            lines.append(f"| `{file['path']}::{method['name']}` | {method['line']}-{method['end_line']} | {method['lines']} | {method['complexity_proxy']} | {method['branch_nesting']} | {'/'.join(flags)} |")
    lines.extend(["", "## 6. 排除文件", ""])
    lines.extend(f"- `{path}`" for path in output["excluded"])
    lines.extend(["", "所有语法位置、方法位置、解析状态及源码 SHA256 均保存在 `counts-after.json`；本表不替代语义审查。"])
    (OUT / "counts-after-by-file.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    capture()
