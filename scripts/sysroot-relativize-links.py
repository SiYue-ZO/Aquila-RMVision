#!/usr/bin/env python3
"""把 sysroot 内的「绝对软链」改写为「相对软链」。

用法：
    python3 sysroot-relativize-links.py <sysroot 路径>

--------------------------------------------------------------------------
为什么必须做这件事
--------------------------------------------------------------------------
Debian 上很多库是这样组织的（三级跳，且前两级是**绝对路径**软链）：

    /usr/lib/aarch64-linux-gnu/libblas.so.3          （绝对软链）
        -> /etc/alternatives/libblas.so.3-aarch64-linux-gnu
            -> /usr/lib/aarch64-linux-gnu/atlas/libblas.so.3   （真身）

我们把板端 /usr/lib 与 /etc/alternatives 都 rsync 到 <sysroot> 之后，这份软链
在**文件内容层面**是完整的。但关键点是：

    ld / gcc / 任何程序读取软链时，是**内核**去解析链接目标；
    内核不认识 --sysroot，它拿 `/etc/alternatives/...` 去**宿主机的真实根目录**找。

于是宿主机上没有 /etc/alternatives/libblas.so.3-aarch64-linux-gnu（宿主是 x86_64，
就算有也是 x86 的同名物），软链就断了 —— 表现为链接期刷屏：

    ld: warning: libblas.so.3, needed by .../libarmadillo.so.10, not found
    ld: .../libarmadillo.so.10: undefined reference to `zgemm_'

报错看起来像"sysroot 缺文件"，实际文件全都在，只是**软链的绝对路径跨不进去**。

改成相对软链后，从 <sysroot> 内任何位置出发都能正确解析，且这个改动只动宿主机上
这份 sysroot 副本，不影响板端。

（同样的问题也解释了为什么 `find <sysroot> -xtype l` 会报出一堆"断链"：
宿主机的 readlink 同样只能按宿主根目录解析绝对软链。）
"""

import os
import sys


def relativize(root: str) -> tuple[int, int, int]:
    """遍历 root，把指向 root 内部的绝对软链改写为相对软链。

    返回 (改写数, 已相对数, 无法解析数)。
    """
    rewritten = already_relative = unresolvable = 0

    for dirpath, dirnames, filenames in os.walk(root, followlinks=False):
        # 目录型软链会出现在 dirnames 里（followlinks=False 保证不跟进去，避免成环）
        entries = list(dirnames) + filenames
        for name in entries:
            path = os.path.join(dirpath, name)
            if not os.path.islink(path):
                continue

            target = os.readlink(path)

            # 已经是相对软链：不用动
            if not os.path.isabs(target):
                already_relative += 1
                continue

            # 绝对目标 → 在 sysroot 内对应哪个路径
            inner = os.path.join(root, target.lstrip("/"))

            # 注意：这里刻意用 lexists/不跟随解析，避免踩到与宿主机根目录混淆的坑。
            if not os.path.lexists(inner):
                # 目标不在 sysroot 内（指向 /proc、/dev 之类，或 sysroot 尚未同步到的东西）
                unresolvable += 1
                continue

            rel = os.path.relpath(inner, dirpath)
            if rel == target:
                already_relative += 1
                continue

            os.remove(path)
            os.symlink(rel, path)
            rewritten += 1

    return rewritten, already_relative, unresolvable


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2

    root = os.path.abspath(sys.argv[1])
    if not os.path.isdir(root):
        print(f"[error] 不是目录: {root}", file=sys.stderr)
        return 2

    print(f"── 改写 sysroot 内的绝对软链（{root}）")
    rewritten, already_relative, unresolvable = relativize(root)
    print(f"   改写: {rewritten}    已是相对: {already_relative}    目标不在 sysroot 内(跳过): {unresolvable}")

    if rewritten:
        print("   （这些软链此前无法从 sysroot 内解析 —— 内核会拿绝对路径去宿主机根目录找）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
