#!/usr/bin/env python3
"""docs 引用体检：文档引用是否都能解析，以及哪些文档没人引用。

用法：
    python3 scripts/check-docs-refs.py            # 只报告，始终退出 0
    python3 scripts/check-docs-refs.py --strict   # 有失效引用时退出 1（给 CI/提交前用）

检查两类引用：
1. **根相对引用**：正文、cpp/hpp 注释、configs yaml、脚本里写的 `docs/...` 路径。
   本项目的文档引用大量出现在代码注释里，只查 md 会漏掉一大半。
2. **markdown 相对链接**：圆括号里写的 `.md` 站内链接，按所在文件目录解析。
   只校验 `.md` 目标——`[code.cpp:77](../x.cpp#L77)` 这类代码锚点行号必然会漂移，不查。

扫描范围是「git 已跟踪 + 未跟踪但未被忽略」的文件，保证新建/刚改名的文档在提交前就能查到。

失效引用不算失败（除非加 --strict）；"孤儿文档"只是提示，说明没有一条路径指向它。
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# 旧 Windows 控制台是 GBK，直接 print 特殊符号会 UnicodeEncodeError
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except (AttributeError, ValueError):
    pass

# 形如 docs/<目录>/<文件>.md；行尾标点不会被吞进匹配
ROOT_REF_RE = re.compile(r"docs/[A-Za-z0-9_][A-Za-z0-9_./-]*\.(?:md|png|jpe?g|svg|gif|webp)")
MD_LINK_RE = re.compile(r"\]\(\s*([^)\s]+?)\s*\)")

# Current single-product documentation has no permitted dangling references.
ALLOW_MISSING: set[str] = set()

# 自己不需要被别处引用的文档
NO_INBOUND_NEEDED = {
    "docs/README.md",
}

SKIP_PREFIXES = ("third_party/", "assets/")
MAX_BYTES = 3 * 1024 * 1024


def repo_files() -> list[str]:
    """已跟踪 + 未跟踪但未被忽略的文件。"""
    out = subprocess.run(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
        cwd=ROOT,
        capture_output=True,
        check=False,
    )
    if out.returncode:
        # Source exports have no Git metadata. Check the same text files without
        # silently skipping the documentation gate or inventing repository history.
        print("[INFO] 无 Git 元数据，使用源码快照文件清单")
        skipped = {".git", "assets", "third_party", "records", "logs", "__pycache__"}
        return [p.relative_to(ROOT).as_posix() for p in ROOT.rglob("*")
                if p.is_file() and not any(part in skipped or part.startswith("build")
                                          for part in p.relative_to(ROOT).parts)]
    return [p for p in out.stdout.decode("utf-8", "replace").split("\0") if p]


def read_text(path: Path) -> str | None:
    try:
        data = path.read_bytes()
    except OSError:
        return None
    if len(data) > MAX_BYTES or b"\0" in data[:4096]:
        return None
    return data.decode("utf-8", "replace")


def main() -> int:
    strict = "--strict" in sys.argv[1:]

    refs: dict[str, list[tuple[str, int]]] = {}

    def add(ref: str, rel: str, lineno: int) -> None:
        refs.setdefault(ref, []).append((rel, lineno))

    for rel in repo_files():
        if rel.startswith(SKIP_PREFIXES):
            continue
        text = read_text(ROOT / rel)
        if text is None:
            continue
        for lineno, line in enumerate(text.splitlines(), 1):
            for match in ROOT_REF_RE.finditer(line):
                add(match.group(0), rel, lineno)
            for match in MD_LINK_RE.finditer(line):
                target = match.group(1)
                if target.startswith(("http://", "https://", "mailto:", "#", "<")):
                    continue
                target = target.split("#", 1)[0]
                if not target.lower().endswith(".md"):
                    continue
                try:
                    ref = (ROOT / rel).parent.joinpath(target).resolve().relative_to(ROOT.resolve())
                except (ValueError, OSError):
                    continue  # 指到仓库外，或路径无法解析
                add(ref.as_posix(), rel, lineno)

    missing = {
        r: where
        for r, where in refs.items()
        if r not in ALLOW_MISSING and not (ROOT / r).exists()
    }

    docs_files = sorted(
        p.relative_to(ROOT).as_posix() for p in (ROOT / "docs").rglob("*") if p.is_file()
    )
    orphans = [
        d
        for d in docs_files
        if d not in refs and d not in NO_INBOUND_NEEDED and not d.startswith("docs/templates/")
    ]

    print(f"docs 引用 {len(refs)} 个（去重），docs 下文件 {len(docs_files)} 个")

    if missing:
        print(f"\n[FAIL] 失效引用 {len(missing)} 个：")
        for ref in sorted(missing):
            print(f"  {ref}")
            for rel, lineno in missing[ref][:6]:
                print(f"      {rel}:{lineno}")
    else:
        print("[ OK ] 失效引用 0 个")

    if orphans:
        print(f"\n[INFO] 无人引用的文档 {len(orphans)} 个（docs/README.md 索引里应有路径指向它）")
        for d in orphans:
            print(f"  {d}")

    return 1 if (missing and strict) else 0


if __name__ == "__main__":
    sys.exit(main())
