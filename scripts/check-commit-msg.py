#!/usr/bin/env python3
"""提交信息规范检查（提交前钩子 / 手动检查）。

规范正文见 docs/guides/commit-conventions.md。

用法：
    python3 scripts/check-commit-msg.py <提交信息文件>          # 钩子会传 .git/COMMIT_EDITMSG
    git log -1 --format=%B | python3 scripts/check-commit-msg.py # 从 stdin 读
    echo "feat(rdk): 示例" | python3 scripts/check-commit-msg.py --strict

分级：
    [错误] 一定失败（退出码 1）：格式不符 / 类型不在白名单 / 主题过长(>100) / 含 wip 之类的词 /
           写了 ! 却没有 BREAKING CHANGE。
    [提示] 默认只打印（退出码 0）：作用域不在词表 / 主题超 50 字符 / fix 没写正文 /
           写了行号却没给 commit 锚点 / issue 塞在主题行。加 --strict 时提示也算失败。

退出码：0 通过；1 有错误（或 --strict 下有提示）。
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except (AttributeError, ValueError):
    pass

TYPES = ("feat", "fix", "docs", "refactor", "perf", "build", "chore", "release", "revert", "test")
SCOPES = (
    "rdk",
    "bpu",
    "daheng",
    "gimbal",
    "auto_aim",
    "calibration",
    "config",
    "tools",
    "scripts",
    "build",
    "telemetry",
    "debug",
    "docs",
)
SUBJECT_RE = re.compile(r"^(?P<type>[a-z]+)(?:\((?P<scope>[^()]+)\))?(?P<bang>!)?: (?P<subject>\S.*)$")
SKIP_RE = re.compile(r"^(Merge |fixup!|squash!|amend!)")
GIT_REVERT_RE = re.compile(r'^Revert ".*"$')
BAD_WORDS = ("wip", "WIP", "临时", "update", "Update", "修改一下", "保存工作区")
LINENO_RE = re.compile(r"[\w./-]+\.\w+:\d+")
COMMIT_ANCHOR_RE = re.compile(r"commit\s+`?[0-9a-f]{7,}`?", re.I)
ISSUE_RE = re.compile(r"issue\s*[A-Z0-9]{4,}", re.I)
TRAILER_RE = re.compile(
    r"^(Closes|Refs|Verified|Touches|Docs|BREAKING CHANGE|Assisted-by)\s*:", re.M
)
# 带单位的实测数字：出现了就提示补 `Verified:`（三态：通过 / 失败 / 未执行）
METRIC_RE = re.compile(r"\d+(?:\.\d+)?\s*(?:ms|fps|%|°|MB|GiB|GB)")

MAX_SUBJECT = 50
# 硬上限：仓库里最长的好例子（perf(bpu) 那条）是 83 字符，再长基本说明细节没挪进正文
HARD_SUBJECT = 100


def read_message(argv):
    positional = [a for a in argv[1:] if not a.startswith("-")]
    if positional:
        try:
            return Path(positional[0]).read_bytes().decode("utf-8", "replace")
        except OSError as exc:
            print(f"[错误] 读不到提交信息文件：{exc}")
            sys.exit(1)
    try:
        return sys.stdin.buffer.read().decode("utf-8", "replace")
    except AttributeError:
        return sys.stdin.read()


def strip_comments(text):
    kept = []
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("#"):
            continue
        if ">8" in stripped and stripped.startswith("#"):
            break
        kept.append(line)
    while kept and not kept[-1].strip():
        kept.pop()
    while kept and not kept[0].strip():
        kept.pop(0)
    return kept


def main():
    strict = "--strict" in sys.argv[1:]
    lines = strip_comments(read_message(sys.argv))

    errors = []
    warnings = []

    if not lines:
        errors.append("提交信息为空")
        report(errors, warnings, strict)
        return

    subject = lines[0].strip()
    body = "\n".join(lines[1:]).strip()

    # 自动生成的信息不检查
    if SKIP_RE.match(subject):
        print(f"[跳过] 自动生成的提交信息：{subject[:60]}")
        return

    soft_revert = False
    if GIT_REVERT_RE.match(subject):
        soft_revert = True
        warnings.append("这是 git revert 的默认格式，建议写成 `revert: <被回滚提交的主题>`")

    match = SUBJECT_RE.match(subject)
    if not match and not soft_revert:
        errors.append(
            "主题行不符合 `<type>(<scope>): 说明`，当前是：" + subject[:60]
        )
    elif match:
        ctype = match.group("type")
        scope = match.group("scope")
        subject_text = match.group("subject")

        if ctype not in TYPES:
            errors.append(f"类型 `{ctype}` 不在白名单：{' / '.join(TYPES)}")
        if scope and scope not in SCOPES:
            warnings.append(
                f"作用域 `{scope}` 不在词表（{' / '.join(SCOPES)}）；新增作用域请同时改规范文档"
            )
        if not subject_text.strip():
            errors.append("主题说明为空")
        if len(subject) > HARD_SUBJECT:
            errors.append(
                f"主题行 {len(subject)} 字符，超过硬上限 {HARD_SUBJECT}——细节该挪进正文或拆成两条"
            )
        elif len(subject) > MAX_SUBJECT:
            warnings.append(f"主题行 {len(subject)} 字符，建议压到 {MAX_SUBJECT} 以内")
        if subject.rstrip().endswith(("。", ".")):
            warnings.append("主题行末尾不要加句号")
        for word in BAD_WORDS:
            if word in subject:
                errors.append(f"主题行含 `{word}`——不是有效的提交主题")
        if match.group("bang") and "BREAKING CHANGE" not in body:
            errors.append("主题写了 `!`，正文必须补 `BREAKING CHANGE: <影响与迁移方法>`")

        if ctype == "fix" and not body:
            warnings.append("fix 类提交建议写清 现象 → 根因 → 改动 → 验证")
        if len(body.splitlines()) > 1 and body.lstrip().startswith(("+", "-", "@@")):
            warnings.append("正文像是在复述 diff；只写 diff 里看不出来的东西")

    if ("issue" in subject.lower()) and not TRAILER_RE.search(body):
        warnings.append("issue 编号建议放 footer（`Closes: issue XXXXX`），不要塞在主题行")

    if not TRAILER_RE.search(body):
        if LINENO_RE.search(body) and not COMMIT_ANCHOR_RE.search(body):
            warnings.append("正文写了 `文件:行号`，但没有注明基于哪个 commit（行号会漂移）")
        if ISSUE_RE.search(body):
            warnings.append("正文提到 issue，建议用 `Closes:` / `Refs:` trailer 收尾")

    if METRIC_RE.search(body) and not re.search(r"^Verified\s*:", body, re.M):
        warnings.append(
            "正文有带单位的实测数字，建议补 `Verified: <通过/失败/未执行>` 说明验证状态"
        )

    report(errors, warnings, strict)


def report(errors, warnings, strict):
    for item in errors:
        print(f"[错误] {item}")
    for item in warnings:
        print(f"[提示] {item}")
    if errors:
        print(f"\n提交被拒绝：{len(errors)} 个错误。规范见 docs/guides/commit-conventions.md")
        print("确认无误时可用 `git commit --no-verify` 跳过钩子。")
        sys.exit(1)
    if warnings and strict:
        print(f"\n--strict 模式：{len(warnings)} 个提示视为失败。")
        sys.exit(1)
    print("提交信息合规 ✓")


if __name__ == "__main__":
    main()
