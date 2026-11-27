"""Check fair initialization and interpolation safety without bag libraries."""
import unittest
import numpy as np
import replay_frozen as replay


class ReplayTest(unittest.TestCase):
    def test_no_extrapolation_or_gap_bridging(self):
        arr=np.zeros((4,17));arr[:,0]=[0.,.01,1.,1.01]
        arr[:,1:4]=arr[:,0,None]
        actual=replay.sample(arr,np.array([-.01,.005,.5,1.005,1.02]))
        self.assertTrue(np.isnan(actual[[0,2,4]]).all())
        np.testing.assert_allclose(actual[[1,3]],np.array([[.005]*3,[1.005]*3]))

    def test_common_prior_no_prebag_velocity_or_attitude(self):
        prior={'calibrated_accelerometer_bias_mps2':[.1,-.2,.08],
               'calibrated_gyro_bias_radps':[.001,.002,.003]}
        selection={'legacy':'legacy_default','eskf':'eskf_matched'}
        for method in replay.METHODS:
            est=replay.estimator(method,selection,prior)
            self.assertTrue(est.calibrated)
            self.assertFalse(est.initialized)
            if method!='legacy':
                np.testing.assert_array_equal(est.calibrated_accel_bias,prior['calibrated_accelerometer_bias_mps2'])
                np.testing.assert_array_equal(est.calibrated_gyro_bias,prior['calibrated_gyro_bias_radps'])

    def test_quaternion_mean_sign_invariance(self):
        # Use enough identical orientations with alternating quaternion signs.
        arr=np.zeros((200,17));arr[:,0]=40.+np.arange(200)*.005
        arr[:,10]=np.where(np.arange(200)%2,1.,-1.)
        result=replay.static_summary({m:arr.copy() for m in replay.METHODS},40.,41.)
        self.assertEqual(result['eskf']['orientation_rms_about_own_mean_deg'],0.)


if __name__=='__main__':unittest.main()
