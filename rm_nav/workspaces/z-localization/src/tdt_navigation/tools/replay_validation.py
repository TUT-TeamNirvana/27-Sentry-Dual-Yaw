#!/usr/bin/env python3
"""Replay actual Livox data through unchanged ZLIO/backend, audit output contracts.
No planning map alignment or robot calibration is inferred from this audit.
"""
import argparse,collections,json,math,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from localization_interfaces.msg import FrontendFrame,FrontendOdometry,FrontendSession
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('bag');ap.add_argument('--backend-config',required=True)
    ap.add_argument('--output',required=True);ap.add_argument('--prior');ap.add_argument('--rate',type=float,default=.5);ap.add_argument('--domain',type=int,default=87);a=ap.parse_args()
    if not 0<a.rate<=1:raise ValueError('audit rate must be in (0,1]')
    os.environ['ROS_DOMAIN_ID']=str(a.domain);os.environ['ROS_LOCALHOST_ONLY']='1'
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=rclpy.create_node('localization_replay_auditor')
    counts=collections.Counter();status_counts=collections.Counter();stamps=collections.defaultdict(list)
    atomic={};transforms={};statuses={};predictions={};identity=set();errors=[];poses=[];subscriptions=[]
    def bounded(store,key,value):
        store[key]=value
        if len(store)>4096:store.pop(next(iter(store)))
    def ts(t):return t.sec*1000000000+t.nanosec
    def frame(f):
        counts['frames']+=1;t=ts(f.odometry.header.stamp);stamps['frames'].append(t)
        if f.cloud.header.stamp!=f.odometry.header.stamp or f.cloud.header.frame_id!=f.odometry.child_frame_id:
            errors.append('atomic cloud/pose stamp or frame mismatch')
        bounded(atomic,t,{'instance':f.instance_id,'epoch':f.epoch,'lidar_updated':f.lidar_updated,'points':f.cloud.width*f.cloud.height})
    def prediction(p):
        counts['predictions']+=1;t=ts(p.odometry.header.stamp);stamps['predictions'].append(t);bounded(predictions,t,(p.instance_id,p.epoch))
    def state(s):
        counts['states']+=1;fields=dict(item.split('=',1) for item in s.data.split(';'))
        status_counts[fields['status']]+=1;bounded(statuses,int(fields['stamp_ns']),fields)
    def tf(m):
        for t in m.transforms:
            if t.header.frame_id=='map' and t.child_frame_id=='odom':
                counts['map_odom_tf']+=1;bounded(transforms,ts(t.header.stamp),True)
    def odom(o):
        counts['map_odometry']+=1;stamps['map_odometry'].append(ts(o.header.stamp));p=o.pose.pose.position;q=o.pose.pose.orientation
        if o.header.frame_id!='map' or o.child_frame_id!='imu' or not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):
            errors.append('invalid map odometry frame/finite pose')
        if abs(math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)-1)>1e-5:errors.append('nonunit output quaternion')
        poses.append([p.x,p.y,p.z])
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for typ,topic,cb,qos in [(FrontendFrame,'/frontend/frame',frame,20),(FrontendOdometry,'/frontend/odometry',prediction,200),
            (FrontendSession,'/frontend/session',lambda s:identity.add((s.instance_id,s.epoch,s.failed,s.reset_required)),latched),
            (String,'/backend_node/localization_state',state,latched),(TFMessage,'/tf',tf,100),(Odometry,'/localization/odometry',odom,200)]:
        subscriptions.append(node.create_subscription(typ,topic,cb,qos))
    processes=[];streams=[];report={'scope':'real sensor bag through upstream localization; no field-map alignment/physical navigation acceptance','bag':str(Path(a.bag).resolve()),'mode':'localization' if a.prior else 'mapping'}
    def spawn(cmd,name):
        f=(out/name).open('w');streams.append(f);p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);processes.append(p);return p
    try:
        cmd=['ros2','launch','bringup','bringup.launch.py','driver:=false','use_sim_time:=true','backend_config:='+str(Path(a.backend_config).resolve()),'mode:='+report['mode']]
        if a.prior:cmd.append('prior_map:='+str(Path(a.prior).resolve()))
        launch=spawn(cmd,'localization.log');deadline=time.monotonic()+12
        while time.monotonic()<deadline and not (node.count_publishers('/frontend/session') and counts['states']):
            rclpy.spin_once(node,timeout_sec=.1)
            if launch.poll() is not None:raise RuntimeError('localization launch exited before ready')
        if not counts['states']:raise RuntimeError('backend did not publish startup state')
        play=spawn(['ros2','bag','play',str(Path(a.bag).resolve()),'--clock','100','--delay','.5','--disable-keyboard-controls','--rate',str(a.rate)],'play.log')
        deadline=time.monotonic()+180
        while play.poll() is None and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if launch.poll() is not None:raise RuntimeError('localization launch exited during replay')
        if play.poll() is None:raise TimeoutError('bag replay exceeded 180 s')
        if play.returncode!=0:raise RuntimeError('bag playback failed')
        # Drain already published DDS samples with a bounded condition window.
        until=time.monotonic()+1
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
        paired=set(atomic)&set(transforms)&set(statuses)
        trusted=[t for t in paired if statuses[t]['pose_trusted']=='true' and statuses[t]['tf_published']=='true' and atomic[t]['lidar_updated']]
        rates={}
        for key,values in stamps.items():
            if len(values)>1:rates[key]={'n':len(values),'sensor_hz':(len(values)-1)*1e9/(values[-1]-values[0]),'nonincreasing':sum(b<=x for x,b in zip(values,values[1:]))}
        report.update(counts=dict(counts),statuses=dict(status_counts),identity=sorted(identity),rates=rates,
                      exact_frame_tf_state_matches=len(paired),trusted_lidar_updated_matches=len(trusted),errors=errors,
                      first_map_pose=poses[0] if poses else None,last_map_pose=poses[-1] if poses else None)
        if counts['frames']<5 or counts['predictions']<20 or counts['map_odometry']<20 or len(trusted)<3 or errors:
            raise AssertionError('insufficient valid localization outputs or exact association; inspect logs')
        report['passed']=True
    except Exception as e:report.update(passed=False,error=repr(e))
    finally:
        for p in reversed(processes):
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
        for f in streams:f.close()
        node.destroy_node();rclpy.shutdown();(out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2));return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
