"""代码指纹：整包内容哈希 + git 状态（供 eval_runner 写进 summary）。

为什么不用单文件 sha：旧实现只哈希 ``eval_runner.py``，补丁节点/参数/场景
改了它也不会变；summary 里的 "code_version" 因此无法定位“这份数据由哪版
策略产出”。这里改为整包（.py/.yaml/.xml/.launch.py）排序后哈希，并附
git describe / commit / dirty。
"""
import hashlib
import subprocess
from pathlib import Path

_HASH_SUFFIXES = (".py", ".yaml", ".yml", ".xml", ".launch.py", ".cfg")
_SKIP_DIRS = {"__pycache__", ".pytest_cache", ".git", "build", "install", "log"}


def find_package_root(start):
    """从文件/目录向上找含 package.xml 的目录；找不到就用自身。"""
    p = Path(start).resolve()
    for cand in (p, p.parent, p.parent.parent):
        if (cand / "package.xml").is_file():
            return cand
    return p


def _hash_files(root):
    root = Path(root)
    files = []
    for p in sorted(root.rglob("*")):
        if not p.is_file():
            continue
        # 只看相对路径里的目录名：安装路径本身可能含 install/build，
        # 用绝对 parts 会把整包误跳过（2026-10-17 实锤 n_files=0）。
        rel_parts = p.relative_to(root).parts
        if any(part in _SKIP_DIRS for part in rel_parts):
            continue
        if p.name.endswith(_HASH_SUFFIXES):
            files.append(p)
    h = hashlib.sha256()
    for p in files:
        rel = p.relative_to(root).as_posix()
        h.update(rel.encode("utf-8"))
        h.update(b"\0")
        h.update(p.read_bytes())
        h.update(b"\0")
    return h.hexdigest()[:12], len(files)


def git_state(root, extra=()):
    """返回 (describe, commit, dirty)；不在 git 仓库/无 git 时为空。"""
    root = Path(root)
    candidates = (root, root.parent, root.parent.parent) + tuple(extra)
    for cand in candidates:
        try:
            desc = subprocess.run(
                ["git", "-C", str(cand), "describe", "--always", "--dirty"],
                capture_output=True, text=True, timeout=15)
            if desc.returncode != 0:
                continue
            commit = subprocess.run(
                ["git", "-C", str(cand), "rev-parse", "--short", "HEAD"],
                capture_output=True, text=True, timeout=15)
            dirty = desc.stdout.strip().endswith("-dirty")
            return desc.stdout.strip(), commit.stdout.strip(), dirty
        except (OSError, subprocess.TimeoutExpired):
            continue
    return "", "", False


def code_version(start=None, source_file=None):
    """整包指纹；start 默认用本文件所在包的根。"""
    here = Path(source_file or __file__).resolve()
    root = find_package_root(start or here.parent)
    sha, n_files = _hash_files(root)
    describe, commit, dirty = git_state(
        root, extra=(Path.cwd(), Path("/mnt/d/导航"), Path("D:/导航")))
    return {
        "sha256_12": sha,
        "n_files": n_files,
        "root": str(root),
        "git": describe,
        "git_commit": commit,
        "git_dirty": dirty,
        "file": str(here),
    }
