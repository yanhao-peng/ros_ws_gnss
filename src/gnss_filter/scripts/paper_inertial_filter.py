#!/usr/bin/env python3
"""Run the frozen inertial estimator instead of an installed catkin relay."""
from pathlib import Path
import runpy

runpy.run_path(str(Path(__file__).resolve().with_name('imu_position_eskf_node.py')),
              run_name='__main__')
