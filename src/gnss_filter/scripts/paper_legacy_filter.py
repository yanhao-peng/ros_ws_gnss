#!/usr/bin/env python3
"""Unique executable name for the comparison's private legacy estimator."""
from pathlib import Path
import runpy

runpy.run_path(str(Path(__file__).resolve().with_name('imu_position_ekf_node.py')),
              run_name='__main__')
