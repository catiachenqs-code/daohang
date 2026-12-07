"""让 pytest 直接以源码树里的包为准（未 colcon build 时也能跑）。"""
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
