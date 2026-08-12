#!/usr/bin/env python3
import math
import random

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, Range
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster


def yaw_to_quat(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


COLOR_TIPO = {
    'normal':  (0.15, 0.60, 0.15, 1.0),
    'agua':    (1.00, 0.55, 0.00, 1.0),
    'cosecha': (1.00, 0.85, 0.10, 1.0),
}

OBSTACULOS = [
    (0.55, 0.30, 0.06, 0.15, 'normal'),
    (-0.40, -0.50, 0.15, 0.06, 'agua'),
    (0.60, -0.60, 0.08, 0.08, 'cosecha'),
    (-0.60, 0.55, 0.08, 0.08, 'normal'),
    (0.10, 0.40, 0.07, 0.07, 'cosecha'),
    (0.30, -0.20, 0.06, 0.06, 'agua'),
    (-0.20, 0.65, 0.06, 0.06, 'normal'),
    (0.70, 0.60, 0.06, 0.06, 'cosecha'),
    (-0.70, -0.20, 0.06, 0.06, 'agua'),
    (0.20, 0.75, 0.06, 0.06, 'cosecha'),
    (-0.55, 0.05, 0.06, 0.06, 'agua'),
]
LIMITE = 1.0
COLOR_TIERRA = (0.80, 0.45, 0.30, 1.0)


def raycast(x, y, theta, max_range):
    step = 0.02
    d = 0.0
    while d < max_range:
        px = x + d * math.cos(theta)
        py = y + d * math.sin(theta)
        if abs(px) > LIMITE or abs(py) > LIMITE:
            return d
        for (cx, cy, hw, hh, _tipo) in OBSTACULOS:
            if (cx - hw) <= px <= (cx + hw) and (cy - hh) <= py <= (cy + hh):
                return d
        d += step
    return max_range


class RoverSimulator(Node):

    def __init__(self):
        super().__init__('rover_simulator')
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v_cmd = 0.0
        self.w_cmd = 0.0

        self.escape_timer = 0
        self.escape_dir = 1.0
        self.check_x = 0.0
        self.check_y = 0.0
        self.steps_since_check = 0

        self.create_subscription(Twist, 'cmd_vel', self.cb_cmd_vel, 10)

        self.pub_pose_real = self.create_publisher(Odometry, 'pose_real', 10)
        self.pub_imu = self.create_publisher(Imu, 'imu', 10)
        self.pub_sonar_f = self.create_publisher(Range, 'sonar_front', 10)
        self.pub_sonar_l = self.create_publisher(Range, 'sonar_left', 10)
        self.pub_sonar_r = self.create_publisher(Range, 'sonar_right', 10)
        self.pub_path = self.create_publisher(Path, 'path_real', 10)
        self.pub_markers = self.create_publisher(MarkerArray, 'obstaculos', 10)
        self.pub_robot_marker = self.create_publisher(Marker, 'robot_real', 10)
        self.pub_suelo = self.create_publisher(Marker, 'suelo', 10)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.dt = 0.05
        self.create_timer(self.dt, self.step)
        self.create_timer(1.0, self.publicar_obstaculos)
        self.create_timer(1.0, self.publicar_suelo)

        self.get_logger().info('Simulador del rover agricola (sin Gazebo) iniciado.')

    def cb_cmd_vel(self, msg):
        self.v_cmd = msg.linear.x
        self.w_cmd = msg.angular.z

    def step(self):
        self.steps_since_check += 1
        if self.steps_since_check >= 20:
            desplazamiento = math.hypot(self.x - self.check_x, self.y - self.check_y)
            if self.escape_timer <= 0 and desplazamiento < 0.03 and abs(self.v_cmd) > 0.02:
                self.escape_timer = 30
                self.escape_dir = random.choice([-1.0, 1.0])
            self.check_x, self.check_y = self.x, self.y
            self.steps_since_check = 0

        if self.escape_timer > 0:
            v_cmd_efectivo = -0.05
            w_cmd_efectivo = self.escape_dir * 1.2
            self.escape_timer -= 1
        else:
            v_cmd_efectivo = self.v_cmd
            w_cmd_efectivo = self.w_cmd

        slip = random.uniform(0.85, 1.05)
        v_real = v_cmd_efectivo * slip
        w_real = w_cmd_efectivo + random.uniform(-0.03, 0.03)

        nx = self.x + v_real * math.cos(self.theta) * self.dt
        ny = self.y + v_real * math.sin(self.theta) * self.dt

        bloqueado = abs(nx) > LIMITE or abs(ny) > LIMITE
        if not bloqueado:
            for (cx, cy, hw, hh, _tipo) in OBSTACULOS:
                if (cx - hw) <= nx <= (cx + hw) and (cy - hh) <= ny <= (cy + hh):
                    bloqueado = True
                    break
        if not bloqueado:
            self.x, self.y = nx, ny
        self.theta += w_real * self.dt

        now = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link_real'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = yaw_to_quat(self.theta)
        self.pub_pose_real.publish(odom)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link_real'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = yaw_to_quat(self.theta)
        self.tf_broadcaster.sendTransform(t)

        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'base_link_real'
        imu.orientation = yaw_to_quat(self.theta + random.gauss(0.0, 0.02))
        self.pub_imu.publish(imu)

        self.publicar_sonar(self.pub_sonar_f, self.theta, now)
        self.publicar_sonar(self.pub_sonar_l, self.theta + math.pi / 2, now)
        self.publicar_sonar(self.pub_sonar_r, self.theta - math.pi / 2, now)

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
        m.ns = 'robot_real'
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = self.x
        m.pose.position.y = self.y
        m.pose.position.z = 0.05
        m.pose.orientation = yaw_to_quat(self.theta)
        m.scale.x, m.scale.y, m.scale.z = 0.30, 0.22, 0.10
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.1, 1.0
        self.pub_robot_marker.publish(m)

    def publicar_sonar(self, pub, angulo, stamp):
        d = raycast(self.x, self.y, angulo, max_range=3.0)
        r = Range()
        r.header.stamp = stamp
        r.header.frame_id = 'base_link_real'
        r.radiation_type = Range.ULTRASOUND
        r.field_of_view = 0.3
        r.min_range = 0.02
        r.max_range = 3.0
        r.range = d
        pub.publish(r)

    def publicar_obstaculos(self):
        arr = MarkerArray()
        for i, (cx, cy, hw, hh, tipo) in enumerate(OBSTACULOS):
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'cultivos'
            m.id = i
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = cx
            m.pose.position.y = cy
            m.pose.position.z = 0.1
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = hw * 2, hh * 2, 0.2
            r, g, b, a = COLOR_TIPO[tipo]
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
            arr.markers.append(m)
        self.pub_markers.publish(arr)

    def publicar_suelo(self):
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'suelo'
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = 0.0
        m.pose.position.y = 0.0
        m.pose.position.z = -0.01
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = 2.0 * LIMITE, 2.0 * LIMITE, 0.02
        r, g, b, a = COLOR_TIERRA
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
        self.pub_suelo.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = RoverSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
