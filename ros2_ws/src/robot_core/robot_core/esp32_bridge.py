#!/usr/bin/env python3
"""Puntea serial dintre Jetson si ESP32.

Inlocuieste vechiul motor_controller.py. Jetson-ul nu mai atinge deloc GPIO
sau I2C - tot hardware-ul e in spatele ESP32-ului, pe un singur cablu USB.

    /cmd_vel (Twist)  --> cinematica inversa --> 4 viteze de roata --> serial
    serial --> pose + twist Pinpoint --> /odom (Odometry) + TF
           --> viteze masurate         --> /wheel_states (JointState)
"""

import math
import threading

import rclpy
import serial
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from robot_core import protocol
from robot_core.mecanum import MecanumKinematics


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class Esp32Bridge(Node):

    def __init__(self):
        super().__init__('esp32_bridge')

        # ---------------- Parametri ----------------
        # Foloseste un nume stabil de tip /dev/esp32 dat de o regula udev.
        # Cu doua dispozitive USB-serial (lidar + ESP32), ordinea in care apar
        # ttyUSB0 si ttyUSB1 depinde de enumerarea la boot si SE SCHIMBA.
        self.declare_parameter('port', '/dev/esp32')
        self.declare_parameter('baud', 921600)
        self.declare_parameter('wheel_radius', 0.048)   # roti goBILDA 96 mm
        self.declare_parameter('lx', 0.10)              # DE MASURAT pe sasiu
        self.declare_parameter('ly', 0.10)              # DE MASURAT pe sasiu
        self.declare_parameter('wheel_speed_max', 32.6)  # 312 rpm -> rad/s
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        p = self.get_parameter
        self.kin = MecanumKinematics(
            p('wheel_radius').value, p('lx').value, p('ly').value
        )
        self.wheel_speed_max = float(p('wheel_speed_max').value)
        self.cmd_timeout = float(p('cmd_timeout').value)
        self.publish_tf = bool(p('publish_tf').value)
        self.odom_frame = p('odom_frame').value
        self.base_frame = p('base_frame').value

        if p('lx').value == 0.10 and p('ly').value == 0.10:
            self.get_logger().warn(
                "lx/ly au valorile implicite. Masoara-le pe sasiu si pune-le in "
                "config/robot.yaml, altfel componenta de rotatie a cinematicii "
                "va fi gresita."
            )

        # ---------------- Serial ----------------
        port = p('port').value
        try:
            self.ser = serial.Serial(port, p('baud').value, timeout=0.05)
        except serial.SerialException as exc:
            self.get_logger().error(f"Nu pot deschide {port}: {exc}")
            raise

        self.reader = protocol.FrameReader()
        self.seq = 0
        self.lock = threading.Lock()
        self.wheel_sp = [0.0, 0.0, 0.0, 0.0]
        self.last_cmd_time = None
        self.last_status = None

        # ---------------- ROS ----------------
        self.create_subscription(Twist, '/cmd_vel', self.cb_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.wheel_pub = self.create_publisher(JointState, '/wheel_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_timer(0.01, self.tx_loop)   # 100 Hz catre ESP32
        self.rx_thread = threading.Thread(target=self.rx_loop, daemon=True)
        self.rx_thread.start()

        self.get_logger().info(f"Punte ESP32 activa pe {port}")

    # ------------------------------------------------------------------
    def cb_cmd_vel(self, msg: Twist):
        wheels = self.kin.inverse(msg.linear.x, msg.linear.y, msg.angular.z)
        wheels = self.kin.scale_to_limits(wheels, self.wheel_speed_max)
        with self.lock:
            self.wheel_sp = [float(w) for w in wheels]
            self.last_cmd_time = self.get_clock().now()

    # ------------------------------------------------------------------
    def tx_loop(self):
        with self.lock:
            wheels = list(self.wheel_sp)
            last = self.last_cmd_time

        # Watchdog pe partea Jetson-ului: daca MPC-ul tace (nod picat, solver
        # blocat), trimitem zero explicit. ESP32-ul are propriul watchdog ca
        # plasa a doua, pentru cazul in care cade legatura USB cu totul.
        stale = last is None or \
            (self.get_clock().now() - last).nanoseconds * 1e-9 > self.cmd_timeout
        if stale:
            wheels = [0.0, 0.0, 0.0, 0.0]

        self.seq = (self.seq + 1) & 0xFFFF
        try:
            self.ser.write(protocol.pack_command(self.seq, wheels, enable=not stale))
        except serial.SerialException as exc:
            self.get_logger().error(f"Scriere serial esuata: {exc}")

    # ------------------------------------------------------------------
    def rx_loop(self):
        while rclpy.ok():
            try:
                chunk = self.ser.read(256)
            except serial.SerialException as exc:
                self.get_logger().error(f"Citire serial esuata: {exc}")
                return
            if not chunk:
                continue
            for payload in self.reader.feed(chunk):
                try:
                    tele = protocol.unpack_telemetry(payload)
                except ValueError as exc:
                    self.get_logger().warn(f"Telemetrie invalida: {exc}")
                    continue
                self.publish(tele)

    # ------------------------------------------------------------------
    def publish(self, tele: dict):
        stamp = self.get_clock().now().to_msg()
        x, y, theta = tele['pose']
        vx, vy, wz = tele['twist']

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.orientation = yaw_to_quaternion(float(theta))
        # Pinpoint raporteaza viteza; daca e in cadru global si nu in cel al
        # robotului, converteste aici. Vezi nota din README - e un test de
        # doua minute pe robot.
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.angular.z = float(wz)
        self.odom_pub.publish(odom)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = float(x)
            tf.transform.translation.y = float(y)
            tf.transform.rotation = yaw_to_quaternion(float(theta))
            self.tf_broadcaster.sendTransform(tf)

        js = JointState()
        js.header.stamp = stamp
        js.name = list(self.kin.WHEEL_NAMES)
        js.velocity = [float(w) for w in tele['wheel_meas']]
        self.wheel_pub.publish(js)

        status = tele['status']
        if status != self.last_status:
            self.get_logger().info(f"ESP32: {protocol.describe_status(status)}")
            self.last_status = status

    # ------------------------------------------------------------------
    def cleanup(self):
        try:
            self.ser.write(protocol.pack_command(0, [0.0] * 4, enable=False))
            self.ser.flush()
        except Exception:
            pass
        finally:
            self.ser.close()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
