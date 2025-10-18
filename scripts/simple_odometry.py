#!/usr/bin/env python3
import math
import rospy
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, TransformStamped
import tf2_ros

def yaw_to_quat(yaw):
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q

class DiffOdom:
    def __init__(self):
        self.R = rospy.get_param("~wheel_radius", 0.135)
        self.L = rospy.get_param("~track_width", 0.84)
        self.left_topic  = rospy.get_param("~left_topic",  "/drive_system_left_motors_feedbacks")
        self.right_topic = rospy.get_param("~right_topic", "/drive_system_right_motors_feedbacks")
        self.l=[0,0]; self.r=[0,0]; self.x=0; self.y=0; self.yaw=0
        self.t_last = rospy.Time.now()
        self.pub = rospy.Publisher("odom", Odometry, queue_size=10)
        self.tf_br = tf2_ros.TransformBroadcaster()
        rospy.Subscriber(self.left_topic,  Float64MultiArray, self.cb_l)
        rospy.Subscriber(self.right_topic, Float64MultiArray, self.cb_r)
        rospy.loginfo("✅ simple_odometry başlatıldı")

    def cb_l(self,m):
        if len(m.data)>=2: self.l=m.data
    def cb_r(self,m):
        if len(m.data)>=2: self.r=m.data

    def step(self):
        t=rospy.Time.now(); dt=(t-self.t_last).to_sec(); self.t_last=t
        if dt<=0: return
        vl=2*math.pi*self.R*((self.l[0]+self.l[1])/2.0/60.0)
        vr=2*math.pi*self.R*((self.r[0]+self.r[1])/2.0/60.0)
        v=(vr+vl)/2.0; w=(vr-vl)/self.L
        self.yaw+=w*dt
        self.x+=v*math.cos(self.yaw)*dt
        self.y+=v*math.sin(self.yaw)*dt
        o=Odometry()
        o.header.stamp=t; o.header.frame_id="odom"; o.child_frame_id="base_link"
        o.pose.pose.position.x=self.x; o.pose.pose.position.y=self.y
        o.pose.pose.orientation=yaw_to_quat(self.yaw)
        o.twist.twist.linear.x=v; o.twist.twist.angular.z=w
        self.pub.publish(o)
        tf=TransformStamped()
        tf.header.stamp=t; tf.header.frame_id="odom"; tf.child_frame_id="base_link"
        tf.transform.translation.x=self.x; tf.transform.translation.y=self.y
        tf.transform.rotation=o.pose.pose.orientation
        self.tf_br.sendTransform(tf)

def main():
    rospy.init_node("simple_odometry")
    n=DiffOdom(); r=rospy.Rate(50)
    while not rospy.is_shutdown(): n.step(); r.sleep()

if __name__=="__main__": main()
