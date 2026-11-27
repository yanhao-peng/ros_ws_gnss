"""Mechanism ablation and independently checked synthetic kinematics."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import run_bias_mechanism_experiment as exp


class BiasExperimentTest(unittest.TestCase):
    def test_kinematics(self):
        h=1.e-4
        for t in (35.,42.,60.,84.):
            p,v,a=exp.translation(t)
            pm,vm,_=exp.translation(t-h)
            pp,vp,_=exp.translation(t+h)
            np.testing.assert_allclose((pp-pm)/(2*h),v,atol=1.e-7)
            np.testing.assert_allclose((vp-vm)/(2*h),a,atol=1.e-7)
            r=exp.attitude_matrix(t)
            np.testing.assert_allclose(r.T@r,np.eye(3),atol=1.e-12)
            np.testing.assert_allclose(exp.rotation_matrix(exp.matrix_quaternion(r)),r,atol=1.e-12)
            thrust=a+np.array([0.,0.,exp.GRAVITY])
            np.testing.assert_allclose(r[:,2],thrust/np.linalg.norm(thrust),atol=1.e-12)

    def test_gyro_propagates_true_attitude(self):
        q=np.array([0.,0.,0.,1.])
        dt=.01
        for t in np.arange(35.,65.,dt):
            q=exp.quaternion_product(q,exp.quaternion_exp(exp.gyro_truth(t+dt/2)*dt))
        target=exp.matrix_quaternion(exp.attitude_matrix(65.))
        self.assertLess(np.linalg.norm(exp.quaternion_difference(target,q)),2.e-6)

    def test_fixed_bias_is_actually_fixed(self):
        f=exp.FixedGyroBiasEskf()
        bg=np.array([.005,-.003,.001])
        f.initialize([0.,0.,0.],[0.,0.,0.,1.],[0.,0.,0.],bg)
        for i in range(150):
            f.predict([.1,.2,exp.GRAVITY],[.02,.01,.005],.01)
            f.correct_position([.01,.02,.005],gate=False)
        np.testing.assert_array_equal(f.state[13:16],bg)
        np.testing.assert_array_equal(f.covariance[12:15,:],np.zeros((3,15)))
        self.assertGreater(np.linalg.norm(f.covariance[:12,:12]),0.)

    def test_full_bias_can_update(self):
        f=exp.InertialEskf()
        bg=np.array([.005,-.003,.001])
        f.initialize([0.,0.,0.],[0.,0.,0.,1.],[0.,0.,0.],bg)
        for i in range(150):
            f.predict([.1,.2,exp.GRAVITY],[.02,.01,.005],.01)
            f.correct_position([.01,.02,.005],gate=False)
        self.assertGreater(np.linalg.norm(f.state[13:16]-bg),1.e-6)

    def test_partition_and_bias(self):
        self.assertFalse(set(exp.DEV_SEEDS)&set(exp.TEST_SEEDS))
        np.testing.assert_allclose(exp.bias(40.,True),exp.bias(40.,False))
        np.testing.assert_allclose(exp.bias(95.,True)-exp.bias(95.,False),[.005,-.004,.003])


if __name__=='__main__':
    unittest.main()
