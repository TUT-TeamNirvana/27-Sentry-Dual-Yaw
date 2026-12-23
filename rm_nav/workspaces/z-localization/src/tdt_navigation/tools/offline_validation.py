#!/usr/bin/env python3
"""Exercise the real navigation executable with synthetic localization in an isolated ROS domain.
No driver, serial port or actuator is opened. Requires ROS Humble environment.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped,TransformStamped
from localization_interfaces.msg import FrontendOdometry,FrontendFrame,FrontendSession
from sensor_msgs.msg import PointField
from tf2_msgs.msg import TFMessage
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_prefix,get_package_share_directory

class Harness:
    def __init__(self,node):
        self.n=node;self.instance=4242;self.epoch=1;self.seq=0;self.latest=None;self.commands=[]
        self.xy=[1.25,6.75];self.velocity=[0.,0.];self.yaw=0.;self.correction=0.;self.feed=True;self.trusted=True
        self.last_frame=0.;self.last_step=time.monotonic();self.next_step=self.last_step
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.session=node.create_publisher(FrontendSession,'/frontend/session',latched)
        self.state=node.create_publisher(String,'/backend_node/localization_state',latched)
        self.frame=node.create_publisher(FrontendFrame,'/frontend/frame',1)
        self.prediction=node.create_publisher(FrontendOdometry,'/frontend/odometry',1)
        self.tf=node.create_publisher(TFMessage,'/tf',10)
        self.goal=node.create_publisher(PoseStamped,'/navigation/goal',1)
        self.sub=node.create_subscription(String,'/navigation/command_preview',self.receive,10)
        self.cancel=node.create_client(Trigger,'/navigation/cancel')
    def receive(self,msg):
        c=json.loads(msg.data);assert c['preview_only'] is True
        assert math.isfinite(c['vx_map']) and math.isfinite(c['vy_map'])
        assert math.hypot(c['vx_map'],c['vy_map'])<=1+1e-9
        assert c['valid'] or (c['vx_map']==0 and c['vy_map']==0)
        if c['valid']:assert c['expires_ns']>c['stamp_ns']
        self.latest=c;self.commands.append(c)
    def publish(self,dt):
        stamp=self.n.get_clock().now().to_msg();now_ns=self.n.get_clock().now().nanoseconds
        desired=[0.,0.]
        if self.latest and self.latest['valid'] and now_ns<=self.latest['expires_ns']:
            desired=[self.latest['vx_map'],self.latest['vy_map']]
        dv=[desired[i]-self.velocity[i] for i in range(2)];length=math.hypot(*dv)
        limit=4.*dt
        if length>limit:dv=[x*limit/length for x in dv]
        self.velocity=[self.velocity[i]+dv[i] for i in range(2)]
        self.xy=[self.xy[i]+self.velocity[i]*dt for i in range(2)]
        self.yaw+=1.5*dt
        p=FrontendOdometry();p.instance_id=self.instance;p.epoch=self.epoch
        o=p.odometry;o.header.frame_id='odom';o.header.stamp=stamp;o.child_frame_id='imu'
        o.pose.pose.position.x=self.xy[0]-self.correction;o.pose.pose.position.y=self.xy[1]
        o.pose.pose.orientation.z=math.sin(self.yaw/2);o.pose.pose.orientation.w=math.cos(self.yaw/2)
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        o.twist.twist.linear.x=c*self.velocity[0]+s*self.velocity[1]
        o.twist.twist.linear.y=-s*self.velocity[0]+c*self.velocity[1];o.twist.twist.angular.z=1.5
        self.prediction.publish(p)
        if not self.feed:return
        wall=time.monotonic()
        if wall-self.last_frame<.095:return
        self.last_frame=wall;self.seq+=1
        session=FrontendSession();session.instance_id=self.instance;session.epoch=self.epoch;self.session.publish(session)
        f=FrontendFrame();f.instance_id=self.instance;f.epoch=self.epoch;f.sequence=self.seq;f.lidar_updated=True;f.begin=stamp;f.odometry=o
        pc=f.cloud;pc.header.stamp=stamp;pc.header.frame_id='imu';pc.height=1;pc.width=36;pc.point_step=12;pc.row_step=pc.width*12;pc.is_dense=True
        pc.fields=[PointField(name=name,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z'))]
        # Synthetic low ground returns; obstacle retention/clearing is tested separately.
        pc.data=b''.join(struct.pack('<fff',2*math.cos(i*math.pi/18),2*math.sin(i*math.pi/18),.01) for i in range(36))
        self.frame.publish(f)
        tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id='map';tf.child_frame_id='odom';tf.transform.translation.x=self.correction;tf.transform.rotation.w=1.
        self.tf.publish(TFMessage(transforms=[tf]))
        self.state.publish(String(data=f"status={'NORMAL' if self.trusted else 'LOST'};pose_trusted={'true' if self.trusted else 'false'};tf_frozen={'false' if self.trusted else 'true'};tf_published=true;epoch={self.epoch};generation=1;pose_revision={self.seq};stamp_ns={stamp.sec*1000000000+stamp.nanosec};reason=synthetic"))
    def pump(self,predicate,timeout):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            now=time.monotonic()
            if now>=self.next_step:
                dt=min(.04,max(.001,now-self.last_step));self.last_step=now;self.next_step=now+.02;self.publish(dt)
            rclpy.spin_once(self.n,timeout_sec=max(0.,min(.02,self.next_step-time.monotonic())))
            if predicate():return True
        return False
    def target(self,xy):
        g=PoseStamped();g.header.frame_id='map';g.header.stamp=self.n.get_clock().now().to_msg();g.pose.position.x=xy[0];g.pose.position.y=xy[1];g.pose.orientation.w=1.;self.goal.publish(g)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--executable');parser.add_argument('--config');parser.add_argument('--site');parser.add_argument('--output',required=True)
    parser.add_argument('--domain',type=int,default=86);args=parser.parse_args()
    os.environ['ROS_DOMAIN_ID']=str(args.domain);os.environ['ROS_LOCALHOST_ONLY']='1'
    root=Path(get_package_share_directory('tdt_navigation'))
    exe=args.executable or str(Path(get_package_prefix('tdt_navigation'))/'lib/tdt_navigation/navigation_node')
    cfg=args.config or str(root/'config/runtime.yaml');site=args.site or str(root/'config/offline_site.yaml')
    out=Path(args.output);out.mkdir(parents=True,exist_ok=True);log=(out/'node.log').open('w')
    rclpy.init();node=rclpy.create_node('navigation_offline_validator');h=Harness(node)
    process=subprocess.Popen([exe,'--ros-args','-p','config_file:='+cfg,'-p','site_file:='+site],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    report={'scope':'synthetic software closed loop; no hardware or absolute localization accuracy claim','checks':{},'domain':args.domain}
    def check(name,predicate,timeout):
        start=time.monotonic();ok=h.pump(predicate,timeout);report['checks'][name]={'passed':ok,'seconds':time.monotonic()-start}
        if not ok:raise AssertionError(name+' failed; latest='+str(h.latest))
    try:
        check('ready_without_goal',lambda:h.latest and h.latest['state']=='READY' and not h.latest['valid'],8)
        goal=[1.25,5.25];h.target(goal)
        check('real_tdt_planner_moves',lambda:h.latest and h.latest['valid'] and math.hypot(h.latest['vx_map'],h.latest['vy_map'])>.02,8)
        check('spinning_gimbal_model_arrives',lambda:h.latest and h.latest['state']=='ARRIVED',15)
        error=math.dist(h.xy,goal);assert error<=.03;report['model_goal_error_m']=error
        # Latch stability, without treating the internal model as external metrology.
        seq=h.latest['sequence'];check('arrival_holds',lambda:h.latest['sequence']>=seq+15 and h.latest['state']=='ARRIVED',2)
        h.target([1.25,6.25]);check('new_goal_moves',lambda:h.latest['valid'] and math.hypot(h.latest['vx_map'],h.latest['vy_map'])>.02,6)
        seq=h.latest['sequence'];h.feed=False
        check('cloud_state_dropout_zero',lambda:h.latest['sequence']>seq and h.latest['state']=='FAULT' and not h.latest['valid'],1)
        h.instance+=1;h.feed=True;seq=h.latest['sequence']
        check('new_instance_fences_old_commands',lambda:h.latest['sequence']>seq and h.latest['instance_id']==h.instance and not h.latest['valid'],2)
        check('new_instance_replans',lambda:h.latest['instance_id']==h.instance and h.latest['valid'],6)
        h.trusted=False;seq=h.latest['sequence']
        check('backend_lost_zero',lambda:h.latest['sequence']>seq and not h.latest['valid'] and h.latest['state']=='FAULT',1)
        h.trusted=True;check('trusted_recovery',lambda:h.latest['valid'],6)
        old=h.latest['frame_revision'];h.correction+=.10
        check('map_jump_changes_revision',lambda:h.latest['frame_revision']>old,2)
        future=h.cancel.call_async(Trigger.Request());check('cancel_response',future.done,3);assert future.result().success
        check('cancel_zero_ready',lambda:h.latest['state']=='READY' and not h.latest['valid'],2)
        h.target([0.,0.]);check('occupied_goal_blocks',lambda:h.latest['state']=='BLOCKED' and not h.latest['valid'],2)
        h.target([float('nan'),0.]);check('nan_goal_revokes',lambda:h.latest['state']=='READY' and not h.latest['valid'],2)
        report['passed']=True
    except Exception as error:
        report['passed']=False;report['error']=repr(error)
    finally:
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
        report['final_model_xy']=h.xy;report['final_model_velocity']=h.velocity
        log.close();node.destroy_node();rclpy.shutdown()
        (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        (out/'commands.jsonl').write_text(''.join(json.dumps(c)+'\n' for c in h.commands))
    print(json.dumps(report,indent=2));return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
