"""Verify branching equals full replay and scoring does not bridge gaps."""
import copy
import unittest
import numpy as np
import run_comparison as run


def toy_data():
    imu=[];position=[];order=[];receipt=[]
    for i in range(501):
        t=i*.01
        imu.append([t,0.,0.,0.,1.,.01,-.02,9.80665,.001,-.002,.001,1.,1.,1.])
        order.append([0,i]);receipt.append(t)
        if i%10==0:
            position.append([t,.01*np.sin(t),.02*np.cos(t),0.])
            order.append([1,len(position)-1]);receipt.append(t)
    return dict(imu=np.array(imu),position=np.array(position),order=np.array(order),receipt=np.array(receipt))


class ComparisonTest(unittest.TestCase):
    def test_independent_branch_matches_full_hidden_replay(self):
        data=toy_data()
        flight=dict(legacy_options=dict(calibration_seconds=.1,minimum_calibration_samples=5),
                    eskf_options=dict(calibration_seconds=.1,minimum_calibration_samples=5,acceleration_model_density=.3))
        # Find the actual first position in [1,2), not an IMU array index.
        first=next(i for i,(kind,j) in enumerate(data['order']) if kind==1 and data['position'][j,0]>=1.)
        window=dict(id='test',start_s=1.,end_s=2.,branch_index=first,stop_index=len(data['order']))
        for method in run.METHODS:
            nominal,captures,_=run.nominal(run.Engine(method,flight),data,[window],[1.,4.])
            before=copy.deepcopy(captures['test'].est)
            branch,_=run.branch(captures['test'],data,window)
            engine=run.Engine(method,flight);rows=[]
            for i in range(len(data['order'])):
                r=engine.step(data,i,(1.,2.))
                if r is not None:rows.append(r)
            full=np.array(rows)
            times=np.arange(1.,2.,.1)
            np.testing.assert_allclose(run.sample(branch,times),run.sample(full,times),atol=1.e-12)
            # Branch processing must leave the reusable prefix unchanged.
            target=captures['test'].est
            if method=='legacy':np.testing.assert_array_equal(target.state,before.state)
            else:np.testing.assert_array_equal(target.filter.state,before.filter.state)

    def test_delayed_callback_retains_first_hidden_timestamp(self):
        data=toy_data()
        # Delay every position callback until 15 ms after its header stamp.
        receipts=np.array([data['imu'][j,0] if kind==0 else data['position'][j,0]+.015 for kind,j in data['order']])
        sorting=np.argsort(receipts,kind='stable')
        data['order']=data['order'][sorting];data['receipt']=receipts[sorting]
        flight=dict(legacy_options=dict(calibration_seconds=.1,minimum_calibration_samples=5),
                    eskf_options=dict(calibration_seconds=.1,minimum_calibration_samples=5,acceleration_model_density=.3))
        first=next(i for i,(kind,j) in enumerate(data['order']) if kind==1 and data['position'][j,0]>=1.)
        w=dict(id='delayed',start_s=1.,end_s=2.,branch_index=first,stop_index=len(data['order']))
        for method in run.METHODS:
            _,caps,_=run.nominal(run.Engine(method,flight),data,[w],[1.,4.])
            branched,_=run.branch(caps['delayed'],data,w)
            engine=run.Engine(method,flight);rows=[]
            for i in range(len(data['order'])):
                r=engine.step(data,i,(1.,2.))
                if r is not None:rows.append(r)
            times=np.arange(1.,2.,.1)
            result=run.sample(branched,times)
            self.assertTrue(np.isfinite(result).all())
            np.testing.assert_allclose(result,run.sample(np.array(rows),times),atol=1.e-12)

    def test_common_coverage_and_3d_identity(self):
        ref=np.zeros((3,3))
        predictions={'legacy':np.array([[3.,4.,12.],[0.,0.,1.],[np.nan]*3]),
                     'eskf':np.array([[0.,0.,1.],[np.nan]*3,[0.,0.,1.]])}
        result=run.score(predictions,ref)
        self.assertEqual(result['legacy']['scored_common_samples'],1)
        self.assertAlmostEqual(result['legacy']['common_coverage'],1/3)
        self.assertAlmostEqual(result['legacy']['spatial_rmse_m'],13.)
        self.assertAlmostEqual(result['legacy']['horizontal_rmse_m'],5.)

    def test_no_interpolation_across_reset_gap(self):
        arr=np.zeros((4,17));arr[:,0]=[0.,.005,1.,1.005]
        prediction=run.sample(arr,np.array([.002,.5,1.002]))
        self.assertTrue(np.isfinite(prediction[[0,2]]).all())
        self.assertTrue(np.isnan(prediction[1]).all())


if __name__=='__main__':unittest.main()
