#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def generar_franjas(limite=0.9, paso=0.25):
    puntos = []
    y = -limite
    ida = True
    while y <= limite + 1e-6:
        if ida:
            puntos.append((-limite, y))
            puntos.append((limite, y))
        else:
            puntos.append((limite, y))
            puntos.append((-limite, y))
        ida = not ida
        y += paso
    return puntos


class ObstacleAvoider(Node):

    def __init__(self):
        super().__init__('obstacle_avoider')

        self.dist_front = 3.0
        self.dist_left = 3.0
        self.dist_right = 3.0

        self.est_x = 0.0
        self.est_y = 0.0
        self.est_theta = 0.0

        self.waypoints = generar_franjas()
        self.wp_idx = 0

        self.avoid_timer = 0
        self.avoid_dir = 1.0

        self.create_subscription(Range, 'sonar_front', self.mk_cb('front'), 10)
        self.create_subscription(Range, 'sonar_left', self.mk_cb('left'), 10)
        self.create_subscription(Range, 'sonar_right', self.mk_cb('right'), 10)
        self.create_subscription(Odometry, 'odom_estimado', self.cb_odom, 10)

        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)

        self.v_max = 0.22
        self.w_max = 0.9
        self.dist_segura = 0.25
        self.dist_llegada = 0.10
        self.AVOID_DURACION = 20

        self.create_timer(0.1, self.decidir)
        self.get_logger().info(f'Navegacion en franjas iniciada con {len(self.waypoints)} waypoints.')

    def mk_cb(self, cual):
        def cb(msg):
            d = msg.range
            if cual == 'front':
                self.dist_front = d
            elif cual == 'left':
                self.dist_left = d
            else:
                self.dist_right = d
        return cb

    def cb_odom(self, msg):
        self.est_x = msg.pose.pose.position.x
        self.est_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.est_theta = math.atan2(siny_cosp, cosy_cosp)

    def costo(self, distancia):
        distancia = max(distancia, 0.01)
        return max(0.0, self.dist_segura / distancia - 1.0)

    def decidir(self):
        cmd = Twist()
        c_frente = self.costo(self.dist_front)

        if self.avoid_timer > 0:
            self.avoid_timer -= 1
            cmd.linear.x = 0.10
            cmd.angular.z = self.avoid_dir * self.w_max
            self.pub_cmd.publish(cmd)
            return

        if c_frente > 0.05:
            c_izq = self.costo(self.dist_left)
            c_der = self.costo(self.dist_right)
            self.avoid_dir = 1.0 if c_izq < c_der else -1.0
            self.avoid_timer = self.AVOID_DURACION
            cmd.linear.x = 0.10
            cmd.angular.z = self.avoid_dir * self.w_max
            self.pub_cmd.publish(cmd)
            return

        if self.wp_idx >= len(self.waypoints):
            self.wp_idx = 0

        tx, ty = self.waypoints[self.wp_idx]
        dx = tx - self.est_x
        dy = ty - self.est_y
        dist = math.hypot(dx, dy)

        if dist < self.dist_llegada:
            self.wp_idx += 1
            self.pub_cmd.publish(cmd)
            return

        rumbo_deseado = math.atan2(dy, dx)
        error = math.atan2(math.sin(rumbo_deseado - self.est_theta),
                            math.cos(rumbo_deseado - self.est_theta))

        if abs(error) > 0.4:
            cmd.linear.x = 0.03
            cmd.angular.z = max(-self.w_max, min(self.w_max, 2.0 * error))
        else:
            cmd.linear.x = self.v_max
            cmd.angular.z = max(-self.w_max, min(self.w_max, 1.5 * error))

        self.pub_cmd.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
