"""Fake-master test: all 12 shadow control calls must refuse, no FCU calls."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import xmlrpc.client
import xml.etree.ElementTree as ET
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState,NavSatFix,Imu
from std_msgs.msg import String,UInt8
from geometry_msgs.msg import PointStamped
from std_srvs.srv import Trigger,TriggerResponse


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--operational-profile',action='store_true')
    profile=parser.parse_args().operational_profile
    groups=('B',) if profile else ('A','B','C')
    prefix=lambda g:'/paper_control' if profile else '/paper_shadow/'+g
    root=Path(__file__).resolve().parents[1]
    env=dict(os.environ,ROS_MASTER_URI='http://127.0.0.1:11335',ROS_IP='127.0.0.1',
             ROS_HOME='/validation/results/shadow_ros_home')
    os.environ.update(env)
    master=subprocess.Popen(['roscore','-p','11335'],env=env,stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT,start_new_session=True)
    nodes=[];running=[True];calls=[];targets=[];statuses={}
    try:
        rpc=xmlrpc.client.ServerProxy(env['ROS_MASTER_URI'])
        deadline=time.monotonic()+15
        while True:
            try:
                if rpc.getPid('/isolated_shadow_test')[0]==1:break
            except OSError:pass
            if time.monotonic()>deadline:raise AssertionError('master startup failed')
            time.sleep(.1)
        rospy.init_node('isolated_shadow_test',disable_signals=True)
        def service(name):
            def handle(_):calls.append(name);return TriggerResponse(True,'fake')
            return handle
        services=[rospy.Service('/fcu_bridge_001/'+n,Trigger,service(n)) for n in ('arm','takeoff','land','disarm')]
        pub={t:rospy.Publisher(t,kind,queue_size=1) for t,kind in [
            ('/odom_global_001',Odometry),('/odom_global_ekf',Odometry),('/odom_global_eskf',Odometry),
            ('/imu_position_ekf/status',String),('/imu_position_eskf/status',String),
            ('/battery_state',BatteryState),('/gnss_global_001',NavSatFix),('/fcu_bridge_001/fcu_base_mode',UInt8),
            ('/imu_global_001',Imu)]}
        subscribers=[rospy.Subscriber('/fcu_bridge_001/square_target',PointStamped,lambda m:targets.append(m),queue_size=10)]
        estimator=[]
        if profile:subscribers.append(rospy.Subscriber('/imu_position_eskf/status',String,
            lambda m:estimator.append(json.loads(m.data)),queue_size=5))
        for group in groups:
            subscribers.append(rospy.Subscriber(prefix(group)+'/status',String,
                lambda m,g=group:statuses.update({g:json.loads(m.data)}),queue_size=5))
        def publish():
            while running[0] and not rospy.is_shutdown():
                for topic in ('/odom_global_001','/odom_global_ekf','/odom_global_eskf'):
                    if profile and topic=='/odom_global_eskf':continue
                    msg=Odometry();msg.header.stamp=rospy.Time.now();msg.header.frame_id='map';msg.pose.pose.orientation.w=1.
                    for axis in (0,7,14):msg.pose.covariance[axis]=.0009
                    pub[topic].publish(msg)
                for topic,model in [('/imu_position_ekf/status','imu_position_ekf_9'),('/imu_position_eskf/status','inertial_eskf_15')]:
                    if profile and topic=='/imu_position_eskf/status':continue
                    pub[topic].publish(String(data=json.dumps(dict(model=model,mode='running',calibration_progress=1.,numerical_faults=0))))
                b=BatteryState();b.voltage=8.;pub['/battery_state'].publish(b)
                g=NavSatFix();g.status.service=(2<<12)|12;pub['/gnss_global_001'].publish(g)
                pub['/fcu_bridge_001/fcu_base_mode'].publish(UInt8(data=0))
                imu=Imu();imu.header.stamp=rospy.Time.now();imu.header.frame_id='base_link'
                imu.orientation.w=1.;imu.linear_acceleration.z=9.80665
                pub['/imu_global_001'].publish(imu);time.sleep(.005 if profile else .02)
        thread=threading.Thread(target=publish,daemon=True);thread.start()
        # Exercise roslaunch's actual executable resolution, including the old
        # image's installed catkin relays. Only replace the estimator with the
        # fake telemetry publisher; controller launch entries stay unchanged.
        tree=ET.parse(root/('launch/paper_comparison_control.launch' if profile else 'launch/paper_comparison_shadow.launch'))
        for node in ([] if profile else list(tree.getroot())):
            if node.attrib.get('name')=='paper_shadow_legacy_filter':
                tree.getroot().remove(node)
            elif node.attrib.get('name')=='paper_shadow_B':
                for param in node.findall('param'):
                    if param.attrib['name']=='feedback_topic':param.set('value','/odom_global_ekf')
                    if param.attrib['name']=='estimator_status_topic':param.set('value','/imu_position_ekf/status')
        launch=Path('/tmp/paper_shadow_test.launch');tree.write(launch)
        env['ROS_PACKAGE_PATH']=str(root)+':/opt/ros_ws_gnss/src:/opt/ros/noetic/share'
        command=['roslaunch',str(launch)]+(['feedback_mode:=legacy_kf'] if profile else [])
        nodes.append(subprocess.Popen(command,env=env,
            stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT,start_new_session=True))
        deadline=time.monotonic()+(50 if profile else 15)
        while len(statuses)<len(groups) or not all(s.get('data_ready') for s in statuses.values()) or (profile and (not estimator or estimator[-1]['mode']!='running')):
            if time.monotonic()>deadline:raise AssertionError(str(statuses))
            time.sleep(.05)
        if profile:
            assert estimator[-1]['numerical_faults']==0 and estimator[-1]['calibration_progress']==1.
            assert statuses['B']['feedback_topic']=='/paper_comparison/legacy_odom'
        for group in groups:
            assert not statuses[group]['ready'] and not statuses[group]['allow_flight_commands']
            assert statuses[group]['comparison_group']==group
            assert statuses[group]['feedback_mode']=={'A':'fcu','B':'legacy_kf','C':'eskf'}[group]
            for name in ('arm','takeoff','land','disarm'):
                endpoint=prefix(group)+'/'+name
                rospy.wait_for_service(endpoint,timeout=3)
                result=rospy.ServiceProxy(endpoint,Trigger)()
                assert not result.success and result.message=='flight_commands_disabled',result
        time.sleep(.3)
        assert calls==[] and targets==[],(calls,len(targets))
        print('PASS: profile='+str(profile)+'; groups='+str(groups)+'; flight services refuse; zero FCU calls and targets')
    finally:
        running[0]=False
        if rospy.core.is_initialized():rospy.signal_shutdown('isolated test done')
        for process in nodes+[master]:
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)


if __name__=='__main__':main()
