"""Installed RF2O process with actual odom_ros2 message types, no fusion yet."""
import math
import subprocess
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from odom_ros2.msg import EstimateStatus, RelativeObservation
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

def until(node,p,timeout=12):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.05)
        if p():return
    raise RuntimeError("timeout")
def settle(node,seconds=.2):
    end=time.monotonic()+seconds
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.025)
def ns(t):return t.sec*10**9+t.nanosec
def main():
    rclpy.init()
    node=Node("rf2o_fixture")
    exe=str(Path(get_package_prefix("rf2o_laser_odometry"))/"lib/rf2o_laser_odometry/rf2o_relative_node")
    cov=[.001,.0001,0.,.0001,.002,0.,0.,0.,.0005]
    config={"source_id":"laser","sensor_frame":"laser","reference_frame":"odom","evidence_stream":"fixture",
        "evidence_epoch":"41","calibration.id":"test_only","calibration.covariance":str(cov),
        "calibration.min_dt":"0.01","calibration.max_dt":"2.0","calibration.max_translation":"0.2",
        "calibration.max_yaw":"0.1","calibration.beams":"601","calibration.angle_min":"-0.7",
        "calibration.angle_increment":"0.008","calibration.range_min":"0.05","calibration.range_max":"20.0",
        "calibration.max_scan_duration_s":"0.0","status_timeout_s":"3.0"}
    args=[exe,"--ros-args"]
    for k,v in config.items():args+=["-p",k+":="+v]
    child=subprocess.Popen(args)
    try:
        out=[];tf=[];legacy=[]
        node.create_subscription(RelativeObservation,"/rf2o/relative",out.append,10)
        node.create_subscription(TFMessage,"/tf",tf.append,10)
        node.create_subscription(Odometry,"/odom_rf2o",legacy.append,10)
        state_pub=node.create_publisher(EstimateStatus,"/odom/estimate_status",10)
        scan_pub=node.create_publisher(LaserScan,"/scan",qos_profile_sensor_data)
        until(node,lambda:scan_pub.get_subscription_count()>0 and state_pub.get_subscription_count()>0)
        def state(gen,epoch=1):
            s=EstimateStatus();s.stamp=node.get_clock().now().to_msg()
            s.timeline_epoch=epoch;s.source_ids=["laser"];s.source_generations=[gen]
            state_pub.publish(s);settle(node)
        def scan(x=.3,y=.4,yaw=0.,size=601):
            s=LaserScan();s.header.frame_id="laser";s.header.stamp=node.get_clock().now().to_msg()
            s.angle_min=-.7;s.angle_increment=.008;s.angle_max=-.7+(size-1)*.008
            s.range_min=.05;s.range_max=20.
            for i in range(size):
                a=yaw-.7+i*.008;dx=math.cos(a);dy=math.sin(a)
                tx=(4-x)/dx if dx>0 else (-3-x)/dx
                ty=(3-y)/dy if dy>0 else (-2-y)/dy
                s.ranges.append(min(tx,ty))
            scan_pub.publish(s);settle(node,.1);return s
        scan();scan(.34,.43,.02);assert not out
        state(7)
        a=scan();b=scan(.34,.43,.02);until(node,lambda:len(out)==1)
        z=out[0];assert ns(z.start_stamp)==ns(a.header.stamp) and ns(z.end_stamp)==ns(b.header.stamp)
        assert z.timeline_epoch==1 and z.source_generation==7 and z.evidence_epoch==41 and z.evidence_sequence==1
        assert list(z.covariance)==cov
        assert all(abs(a-b)<.015 for a,b in zip(z.delta,[.04,.03,.02]))
        scan_pub.publish(b);settle(node);assert len(out)==1
        c=scan();assert len(out)==1
        d=scan(.34,.43,.02);until(node,lambda:len(out)==2)
        assert ns(out[1].start_stamp)==ns(c.header.stamp)>ns(z.end_stamp)
        assert out[1].evidence_sequence==2
        scan();state(8)
        scan(size=100);scan();assert len(out)==2
        scan(.34,.43,.02);until(node,lambda:len(out)==3)
        assert out[-1].source_generation==8 and out[-1].evidence_sequence==3
        assert not tf and not legacy
        print("RF2O_RELATIVE_PRODUCER_PASS")
    finally:
        child.terminate()
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
