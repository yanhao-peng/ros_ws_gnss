"""A/B/C feedback semantics and acquisition labels; no ROS/hardware."""
import ast
import math
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np

PACKAGE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PACKAGE/'src'))
from gnss_filter.feedback_control import EskfPositionFeedback,FeedbackUnavailable
from gnss_filter.experiment_recording import ExperimentRecording
from gnss_filter.eskf import vector


def feed(core,now=1.):
    core.set_position('raw',now,[.2,-.1,.08])
    core.battery=(now,7.5);core.gnss=(now,2,12)
    if core.feedback_mode!='fcu':
        core.set_position('fused',now,[0.,0.,0.],[.0009]*3)
        core.estimator=(now,dict(model='inertial_eskf_15' if core.feedback_mode=='eskf' else 'imu_position_ekf_9',
                                mode='running',calibration_progress=1.,numerical_faults=0))


class ComparisonFeedbackTest(unittest.TestCase):
    def test_A_is_uncompensated_and_does_not_invent_covariance(self):
        core=EskfPositionFeedback(feedback_mode='fcu');feed(core)
        self.assertIsNone(core.fused);self.assertIsNone(core.estimator)
        core.prepare_takeoff(1.);core.stage='active';core.set_target(1.,[1.,2.,1.])
        np.testing.assert_array_equal(core.command(1.),[1.,2.,1.])
        np.testing.assert_array_equal(core.origin,[.2,-.1,.08])

    def test_B_and_C_use_selected_estimate_in_same_inner_loop(self):
        for mode in ('legacy_kf','eskf'):
            core=EskfPositionFeedback(feedback_mode=mode);feed(core)
            core.prepare_takeoff(1.);core.stage='active';core.set_target(1.,[1.,2.,1.])
            np.testing.assert_allclose(core.command(1.)-core.raw[1],core.desired-core.fused[1])

    def test_B_requires_calibration_and_rejects_C_model(self):
        core=EskfPositionFeedback(feedback_mode='legacy_kf');feed(core)
        core.estimator[1]['calibration_progress']=.9
        with self.assertRaises(FeedbackUnavailable):core.prepare_takeoff(1.)
        feed(core);core.estimator[1]['model']='inertial_eskf_15'
        with self.assertRaises(FeedbackUnavailable):core.prepare_takeoff(1.)
        feed(core);core.estimator[1].pop('model')
        core.prepare_takeoff(1.)  # Legacy deployed status lacks a model field.

    def test_all_groups_keep_battery_gnss_stale_and_boundary_guards(self):
        for mode in ('fcu','legacy_kf','eskf'):
            core=EskfPositionFeedback(feedback_mode=mode);feed(core)
            core.battery=(1.,5.1)
            with self.assertRaises(FeedbackUnavailable):core.prepare_takeoff(1.)
            feed(core);core.gnss=(1.,0,12)
            with self.assertRaises(FeedbackUnavailable):core.prepare_takeoff(1.)
            feed(core)
            with self.assertRaises(FeedbackUnavailable):core.prepare_takeoff(1.5)
            feed(core);core.prepare_takeoff(1.);core.stage='active'
            with self.assertRaises(FeedbackUnavailable):core.set_target(1.,[20.,0.,1.])

    def test_default_C_matches_saved_validated_core(self):
        path=PACKAGE/'test/fixtures/validated_feedback_control.py'
        tree=ast.parse(path.read_text(encoding='utf-8'))
        nodes=[n for n in tree.body if isinstance(n,ast.ClassDef)]
        scope=dict(np=np,math=math,vector=vector)
        exec(compile(ast.Module(body=nodes,type_ignores=[]),str(path),'exec'),scope)
        old=scope['EskfPositionFeedback']();old.feedback_mode='eskf'
        new=EskfPositionFeedback()
        for core in (old,new):feed(core);core.prepare_takeoff(1.);core.stage='active'
        for xyz in ([0.,0.,1.],[5.,0.,1.],[5.,5.,1.],[0.,5.,1.],[0.,0.,1.]):
            old.set_target(1.,xyz);new.set_target(1.,xyz)
            np.testing.assert_array_equal(old.command(1.),new.command(1.))

    def test_recordings_cannot_mislabel_A_B_as_C(self):
        with tempfile.TemporaryDirectory() as folder:
            for mode,group in [('fcu','A'),('legacy_kf','B'),('eskf','C')]:
                rec=ExperimentRecording(folder,5.,5.1,feedback_mode=mode)
                self.assertEqual(rec.metadata['comparison_group'],group)
                self.assertEqual(rec.metadata['feedback_mode'],mode)
                self.assertIn('/odom_global_ekf',rec.metadata['topics'])
                self.assertIn('/paper_comparison/legacy_odom',rec.metadata['topics'])
                self.assertIn('/paper_comparison/legacy_status',rec.metadata['topics'])
        with self.assertRaises(ValueError):EskfPositionFeedback(feedback_mode='invalid')


if __name__=='__main__':unittest.main()
