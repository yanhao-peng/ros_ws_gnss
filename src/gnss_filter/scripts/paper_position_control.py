#!/usr/bin/env python3
"""Unique executable name avoids catkin resolving an older installed controller."""
from pathlib import Path
import runpy

runpy.run_path(str(Path(__file__).resolve().with_name('eskf_position_control_node.py')),
              run_name='__main__')
