"""整包指纹测试：内容哈希必须随任意受管文件变化。"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_navigation.fingerprint import (  # noqa: E402
    code_version, find_package_root)


def _make_pkg(tmp_path):
    (tmp_path / "package.xml").write_text("<package/>", encoding="utf-8")
    pkg = tmp_path / "my_pkg"
    pkg.mkdir()
    (pkg / "__init__.py").write_text("", encoding="utf-8")
    (pkg / "node.py").write_text("print('a')\n", encoding="utf-8")
    (pkg / "config.yaml").write_text("a: 1\n", encoding="utf-8")
    cache = pkg / "__pycache__"
    cache.mkdir()
    (cache / "node.cpython-313.pyc").write_bytes(b"junk")
    return tmp_path, pkg


def test_find_root_prefers_package_xml(tmp_path):
    root, pkg = _make_pkg(tmp_path)
    assert find_package_root(pkg) == root


def test_hash_changes_with_content(tmp_path):
    root, pkg = _make_pkg(tmp_path)
    v1 = code_version(start=root, source_file=pkg / "node.py")
    assert v1["n_files"] == 4   # package.xml + __init__.py + node.py + config.yaml
    (pkg / "config.yaml").write_text("a: 2\n", encoding="utf-8")
    v2 = code_version(start=root, source_file=pkg / "node.py")
    assert v1["sha256_12"] != v2["sha256_12"]


def test_pycache_ignored(tmp_path):
    root, pkg = _make_pkg(tmp_path)
    v1 = code_version(start=root, source_file=pkg / "node.py")
    (pkg / "__pycache__" / "extra.pyc").write_bytes(b"more")
    v2 = code_version(start=root, source_file=pkg / "node.py")
    assert v1["sha256_12"] == v2["sha256_12"]


def test_install_path_is_not_skipped(tmp_path):
    """安装路径含 install/ 时不能把整包跳过（真实 bug：n_files=0）。"""
    root = tmp_path / "install" / "share"
    pkg = root / "my_pkg"
    pkg.mkdir(parents=True)
    (root / "package.xml").write_text("<package/>", encoding="utf-8")
    (pkg / "node.py").write_text("print('x')\n", encoding="utf-8")
    v = code_version(start=root, source_file=pkg / "node.py")
    assert v["n_files"] == 2
    assert v["sha256_12"] != "e3b0c44298fc"
