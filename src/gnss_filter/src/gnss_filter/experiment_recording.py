#!/usr/bin/env python3
"""Record an explicitly started experiment and its outcome; never controls FCU."""

from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import subprocess
import time
import uuid


TOPICS = ["/imu_global_001", "/odom_global_001", "/odom_global_eskf",
          "/odom_global_ekf", "/imu_position_ekf/status",
          "/paper_comparison/legacy_odom", "/paper_comparison/legacy_status",
          "/imu_position_eskf/status", "/eskf_control/status", "/eskf_control/target",
          "/fcu_bridge_001/square_target", "/battery_state", "/gnss_global_001",
          "/fcu_bridge_001/fcu_base_mode", "/fcu_bridge_001/fcu_custom_mode",
          "/fcu_bridge_001/fcu_system_status"]


class ExperimentRecording:
    def __init__(self, root, side_m, landing_voltage, feedback_mode='eskf'):
        groups = {'fcu': 'A', 'legacy_kf': 'B', 'eskf': 'C'}
        if feedback_mode not in groups:
            raise ValueError('unsupported feedback mode')
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        prefix = 'eskf_flight_' if feedback_mode == 'eskf' else 'paper_flight_'+groups[feedback_mode]+'_'
        self.folder = Path(root) / (prefix+stamp+"_"+uuid.uuid4().hex[:6])
        methods = {'fcu': 'original_fcu_position_feedback', 'legacy_kf': 'legacy_9state_kf_position_feedback',
                   'eskf': 'inertial_eskf_15_position_feedback'}
        self.metadata = dict(method=methods[feedback_mode], feedback_mode=feedback_mode,
                             comparison_group=groups[feedback_mode], planned_square_side_m=side_m,
                             height_m=1., landing_voltage=landing_voltage,
                             started_utc=stamp, topics=TOPICS, outcome="recording")
        self.process = self.log = None

    def __enter__(self):
        self.folder.mkdir(parents=True, exist_ok=False)
        self._save()
        self.log = (self.folder / "recorder.log").open("w")
        try:
            self.process = subprocess.Popen(
                ["rosbag", "record", "--buffsize=64", "--output-name="+str(self.folder/"flight.bag")]
                + TOPICS, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+2.
            while not (self.folder/'flight.bag.active').exists():
                self.require_running()
                if time.monotonic() >= deadline:
                    raise OSError("experiment recording file did not open within 2 seconds")
                time.sleep(.02)
        except OSError:
            self.finish("recorder_start_failed")
            raise
        return self

    def require_running(self):
        if self.process is None or self.process.poll() is not None:
            raise OSError("experiment recorder exited before flight request")

    def _save(self):
        (self.folder/"experiment.json").write_text(
            json.dumps(self.metadata, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")

    def finish(self, outcome, error=None):
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=3.)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=3.)
        if self.log is not None:
            self.log.close()
        self.metadata.update(outcome=outcome,
                             error=str(error) if error is not None else None,
                             finished_utc=datetime.now(timezone.utc).isoformat(),
                             recorder_exit_code=self.process.returncode if self.process is not None else None)
        self._save()

    def __exit__(self, kind, error, _traceback):
        self.finish("route_complete_land_requested" if kind is None else "aborted", error)
        return False
