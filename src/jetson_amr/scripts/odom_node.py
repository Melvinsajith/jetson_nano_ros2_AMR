#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

class Odom(Node):
    def __init__(self):
        super().__init__('estimated_odometry')
        self.declare_parameter('imu_topic','/imu/data')
        self.declare_parameter('gyro_bias',0.0)
        self.declare_parameter('gyro_sign',1.0)
        self.declare_parameter('linear_scale',1.0)
        self.x=self.y=self.yaw=self.v=self.gz=0.0
        self.cmd_time=self.imu_time=None
        self.last=self.now()
        self.create_subscription(Twist,'/cmd_vel',self.cmd,10)
        self.create_subscription(Imu,self.get_parameter('imu_topic').value,self.imu,qos_profile_sensor_data)
        self.pub=self.create_publisher(Odometry,'/odom',10)
        self.tf=TransformBroadcaster(self)
        self.create_timer(0.05,self.tick)
        self.get_logger().info('Estimated odometry: command translation + IMU gyro Z; not measured position')
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9
    def cmd(self,m):
        self.v=m.linear.x if math.isfinite(m.linear.x) else 0.0
        self.cmd_time=self.now()
    def imu(self,m):
        if m.angular_velocity_covariance[0] != -1 and math.isfinite(m.angular_velocity.z):
            self.gz=m.angular_velocity.z
            self.imu_time=self.now()
    def tick(self):
        now=self.now(); dt=now-self.last; self.last=now
        if not 0 < dt < 0.25: return
        fresh=self.imu_time is not None and 0 <= now-self.imu_time < 0.5
        w=(self.gz-self.get_parameter('gyro_bias').value)*self.get_parameter('gyro_sign').value if fresh else 0.0
        v=max(-0.15,min(0.15,self.v))*self.get_parameter('linear_scale').value if fresh and self.cmd_time is not None and 0 <= now-self.cmd_time < 0.5 else 0.0
        self.x+=v*math.cos(self.yaw+w*dt/2)*dt
        self.y+=v*math.sin(self.yaw+w*dt/2)*dt
        self.yaw=math.atan2(math.sin(self.yaw+w*dt),math.cos(self.yaw+w*dt))
        stamp=self.get_clock().now().to_msg()
        o=Odometry(); o.header.stamp=stamp; o.header.frame_id='odom'; o.child_frame_id='base_footprint'
        o.pose.pose.position.x=self.x; o.pose.pose.position.y=self.y
        o.pose.pose.orientation.z=math.sin(self.yaw/2); o.pose.pose.orientation.w=math.cos(self.yaw/2)
        o.twist.twist.linear.x=v; o.twist.twist.angular.z=w
        for i,val in enumerate([10.,10.,1000.,1000.,1000.,10.]):
            o.pose.covariance[i*7]=val; o.twist.covariance[i*7]=val
        self.pub.publish(o)
        t=TransformStamped(); t.header=o.header; t.child_frame_id=o.child_frame_id
        t.transform.translation.x=self.x; t.transform.translation.y=self.y; t.transform.rotation=o.pose.pose.orientation
        self.tf.sendTransform(t)

def main():
    rclpy.init(); node=Odom()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
