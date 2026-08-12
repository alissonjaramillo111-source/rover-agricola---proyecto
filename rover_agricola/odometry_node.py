#!/usr/bin/env python3
"""
Odometria "creida" por el robot: integra cmd_vel asumiendo que las ruedas
obedecen perfectamente (sin saber que hay slip). Por eso diverge del
/pose_real que publica simulator_node -- esa divergencia ES la evidencia
de deriva que pide el proyecto.

Luego se corrige el angulo fusionando con /imu (filtro complementario),
demostrando cuanta deriva angular se logra mitigar.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def quat_to_yaw(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class OdometryEstimador(Node):

    def __init__(self):
        super().__init__('odometry_estimador')

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.v_cmd = 0.0
        self.w_cmd = 0.0

        self.theta_imu = 0.0
        self.have_imu = False
        self.alpha_fusion = 0.03

        self.create_subscription(Twist, 'cmd_vel', self.cb_cmd_vel, 10)
        self.create_subscription(Imu, 'imu', self.cb_imu, 10)

        self.pub_odom = self.create_publisher(Odometry, 'odom_estimado', 10)
        self.pub_path = self.create_publisher(Path, 'path_estimado', 10)
        self.pub_marker = self.create_publisher(Marker, 'robot_estimado', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.dt = 0.05
        self.create_timer(self.dt, self.integrar)

        self.get_logger().info('Nodo de odometria estimada (dead-reckoning + fusion IMU) iniciado.')

    def cb_cmd_vel(self, msg: Twist):
        self.v_cmd = msg.linear.x
        self.w_cmd = msg.angular.z

    def cb_imu(self, msg: Imu):
        self.theta_imu = quat_to_yaw(msg.orientation)
        self.have_imu = True

    def integrar(self):
        self.x += self.v_cmd * math.cos(self.theta) * self.dt
        self.y += self.v_cmd * math.sin(self.theta) * self.dt
        self.theta += self.w_cmd * self.dt

        if self.have_imu:
            error = math.atan2(
                math.sin(self.theta_imu - self.theta),
                math.cos(self.theta_imu - self.theta),
            )
            self.theta += self.alpha_fusion * error

        self.publicar()

    def publicar(self):
        now = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = yaw_to_quat(self.theta)
        self.pub_odom.publish(odom)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = yaw_to_quat(self.theta)
        self.tf_broadcaster.sendTransform(t)

        pose_st = PoseStamped()
        pose_st.header.stamp = now
        pose_st.header.frame_id = 'odom'
        pose_st.pose.position.x = self.x
        pose_st.pose.position.y = self.y
        pose_st.pose.orientation = yaw_to_quat(self.theta)
        self.path.header.stamp = now
        self.path.poses.append(pose_st)
        if len(self.path.poses) > 2000:
            self.path.poses.pop(0)
        self.pub_path.publish(self.path)

        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = now
        m.ns = 'robot_estimado'
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = self.x
        m.pose.position.y = self.y
        m.pose.position.z = 0.05
        m.pose.orientation = yaw_to_quat(self.theta)
        m.scale.x, m.scale.y, m.scale.z = 0.30, 0.22, 0.10
        m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.15, 0.15, 0.6
        self.pub_marker.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryEstimador()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
