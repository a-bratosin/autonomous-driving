#!/usr/bin/env python3
"""Puntea serial Jetson <-> ESP32 pentru basic_for200hz.ino, modul stream.

    /mpc/plan (trajectory_msgs/MultiDOFJointTrajectory) --> cadre PLAN --> ESP32
    ESP32 --> cadre TELE (50 Hz) --> /odom (+ TF odom -> base_link), /wheel_states,
                                     /esp32/ref (tinta urmarita acum pe ESP32)
    mesajele text (STREAM,start / STREAM,stop,motiv) --> /esp32/status

Planul: header.stamp = momentul punctului 0 (ceasul ROS), points[k].time_from_start la
pas constant (0.1 s), transforms[0] = x, y, unghi, velocities[0] = vx, vy, w, toate in
cadrul odom (terenul). Puntea traduce momentul in ceasul ESP32 si unghiurile in unghi
continuu (ESP32 interpoleaza liniar intre puncte).

Ceasul: offset = min(primire - t_trimis) pe ultimele 2 s, ca in unelte_test/stream_test.py.
/odom poarta momentul citirii Pinpoint (t_poz) tradus in ceasul ROS; MPC-ul il pune
inapoi in plan, deci ambele treceri folosesc acelasi offset.

Siguranta:
  - daca nu vine plan nou timp de plan_timeout (dupa ce a venit unul), trimite STOP;
  - la oprirea nodului trimite STOP si "x";
  - ESP32 se opreste singur la 300 ms fara plan, abatere > 10 cm / 20 grd, Pinpoint mut.
Dupa un STOP din orice motiv, ESP32 iese din stream; puntea reintra ("stream", fara
mutarea originii) doar la urmatorul plan, nu de la sine.
"""

import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import MultiDOFJointTrajectory

from robot_core import protocol as P

WHEEL_NAMES = ('m1_fata_stanga', 'm2_spate_stanga', 'm3_spate_dreapta', 'm4_fata_dreapta')


def yaw_to_quaternion(yaw):
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class EspClock(object):
    """Ceasul ESP32 estimat pe Jetson (secunde ale ceasului ROS / time.time())."""

    def __init__(self, window=2.0):
        self.window = window
        self.samples = []
        self.hi = 0
        self.last = None

    def unwrap(self, t32):
        if self.last is not None and t32 < self.last and self.last - t32 > 1 << 31:
            self.hi += 1 << 32
        self.last = t32
        return self.hi + t32

    def add(self, host_t, t_send_us):
        esp = self.unwrap(t_send_us) / 1e6
        self.samples.append((host_t, host_t - esp))
        while self.samples and host_t - self.samples[0][0] > self.window:
            self.samples.pop(0)

    def ready(self):
        return len(self.samples) >= 5

    def offset(self):
        return min(o for _, o in self.samples)

    def spread(self):
        offs = [o for _, o in self.samples]
        return max(offs) - min(offs)

    def host_of(self, t_us, ref_send_us):
        """Momentul ROS al unui marcaj ESP32 apropiat de ultimul t_trimis."""
        esp = (self.hi + ref_send_us + P.us_diff(t_us, ref_send_us)) / 1e6
        return esp + self.offset()

    def esp_us(self, host_t):
        return int(round((host_t - self.offset()) * 1e6)) & 0xFFFFFFFF


class Esp32Bridge(Node):

    def __init__(self):
        super().__init__('esp32_bridge')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('reset_origin', True)    # "stream r": pozitia de acum = 0
        self.declare_parameter('plan_timeout', 0.25)    # s fara plan nou -> STOP
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('esp_feedback', True)    # corectia PD pe ESP32 (varianta B)
        self.declare_parameter('log_file', '')          # CSV ca la stream_test.py; '' = fara
        # v2: stratul de siguranta (obstacle_node, /safety/state). Cu use_safety, "stop" de
        # acolo sau lipsa mesajelor mai mult de safety_timeout -> STOP la ESP32.
        self.declare_parameter('use_safety', False)
        self.declare_parameter('safety_timeout', 0.5)

        gp = self.get_parameter
        self.plan_timeout = float(gp('plan_timeout').value)
        self.publish_tf = bool(gp('publish_tf').value)
        self.odom_frame = gp('odom_frame').value
        self.base_frame = gp('base_frame').value
        self.esp_fb = bool(gp('esp_feedback').value)
        self.use_safety = bool(gp('use_safety').value)
        self.safety_timeout = float(gp('safety_timeout').value)
        self.last_safety = None
        self.safety_tripped = False

        port = gp('port').value
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate = port, int(gp('baud').value)
        self.ser.timeout, self.ser.write_timeout = 0.005, 1.0
        # Pe Linux open() ridica DTR si RTS impreuna si placa nu se reseteaza. Nu le
        # atingem dupa aceea (vezi unelte_test/pidf.py).
        self.ser.open()
        time.sleep(0.3)
        self.ser.reset_input_buffer()

        self.wlock = threading.Lock()
        self.reader = P.FrameReader()
        self.clock = EspClock()
        self.streaming = False
        self.want_stream = False      # am cerut "stream", asteptam STREAM,start
        self.plan_seen = False        # a venit macar un plan in stream-ul curent
        self.last_plan_host = None
        self.seq = 0
        self.h_cont = None            # unghiul masurat, continuu
        self.last_status = None
        self.n_tele = 0
        self.n_plan = 0

        self.log = None
        log_path = gp('log_file').value
        if log_path:
            self.log = open(log_path, 'w')
            self.log.write('t_host,seq,status,t_pose_us,t_send_us,x,y,h,vx,vy,w,'
                           'rpm1,rpm2,rpm3,rpm4,ref_x,ref_y,ref_h,bad_frames\n')

        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.wheel_pub = self.create_publisher(JointState, '/wheel_states', 10)
        self.ref_pub = self.create_publisher(PoseStamped, '/esp32/ref', 10)
        self.status_pub = self.create_publisher(String, '/esp32/status', latched)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(MultiDOFJointTrajectory, '/mpc/plan', self.cb_plan, 10)
        if self.use_safety:
            self.create_subscription(String, '/safety/state', self.cb_safety, 10)
        self.create_timer(0.05, self.watchdog)
        self.create_timer(5.0, self.report)

        # Daca ESP32 era ramas in stream de la o rulare oprita brusc, "x" il scoate.
        self.write(b'\x00x\n')
        time.sleep(0.2)
        self.ser.reset_input_buffer()
        self.start_stream(reset=bool(gp('reset_origin').value))

        self.rx_thread = threading.Thread(target=self.rx_loop, daemon=True)
        self.rx_thread.start()
        self.get_logger().info('Punte ESP32 pe %s (%d baud)' % (port, self.ser.baudrate))

    # ------------------------------------------------------------------
    def write(self, data):
        with self.wlock:
            try:
                self.ser.write(data)
            except serial.SerialException as exc:
                self.get_logger().error('Scriere seriala esuata: %s' % exc)

    def start_stream(self, reset):
        self.want_stream = True
        self.plan_seen = False
        self.write(b'stream r\n' if reset else b'stream\n')

    def send_stop(self, why):
        self.write(P.pack_stop())
        self.get_logger().info('STOP trimis (%s)' % why)
        self.plan_seen = False

    def status(self, text):
        self.status_pub.publish(String(data=text))

    # ------------------------------------------------------------------
    def cb_plan(self, msg):
        if self.safety_tripped:
            return                    # dupa o oprire de siguranta nu mai reintram in stream
        if not self.clock.ready():
            self.get_logger().warn('Plan ignorat: ceasul ESP32 inca nu e sincronizat',
                                   throttle_duration_sec=1.0)
            return
        if not self.streaming:
            if not self.want_stream:
                self.get_logger().info('Plan nou dupa iesirea din stream: reintru (fara mutarea originii)')
                self.start_stream(reset=False)
            return
        pts = msg.points[:P.MAX_PLAN]
        if not pts:
            return
        t0_host = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t_first = pts[0].time_from_start.sec + pts[0].time_from_start.nanosec * 1e-9
        if len(pts) > 1:
            t1 = pts[1].time_from_start.sec + pts[1].time_from_start.nanosec * 1e-9
            dt = t1 - t_first
        else:
            dt = 0.1
        out = []
        h_prev = None
        for p in pts:
            tr = p.transforms[0]
            h = quaternion_to_yaw(tr.rotation)
            # unghi continuu de-a lungul planului, pornind langa unghiul masurat
            base = h_prev if h_prev is not None else (self.h_cont if self.h_cont is not None else 0.0)
            h = base + wrap_pi(h - base)
            h_prev = h
            v = p.velocities[0] if p.velocities else None
            out.append((tr.translation.x, tr.translation.y, h,
                        v.linear.x if v else 0.0, v.linear.y if v else 0.0, v.angular.z if v else 0.0))
        self.seq = (self.seq + 1) & 0xFFFF
        frame = P.pack_plan(self.seq, self.clock.esp_us(t0_host + t_first), dt, out, fb=self.esp_fb)
        self.write(frame)
        self.plan_seen = True
        self.last_plan_host = time.time()
        self.n_plan += 1

    # ------------------------------------------------------------------
    def cb_safety(self, msg):
        self.last_safety = time.time()
        if msg.data.startswith('stop') and self.streaming and not self.safety_tripped:
            self.safety_tripped = True
            self.get_logger().error('SIGURANTA: obstacol in calea robotului (%s)' % msg.data)
            self.send_stop('siguranta lidar')
            self.status('stop,siguranta lidar')

    def watchdog(self):
        if self.streaming and self.plan_seen and self.last_plan_host is not None \
                and time.time() - self.last_plan_host > self.plan_timeout:
            self.send_stop('niciun plan de %.0f ms' % (self.plan_timeout * 1000))
        if self.use_safety and self.streaming and self.plan_seen and not self.safety_tripped and \
                (self.last_safety is None or time.time() - self.last_safety > self.safety_timeout):
            self.safety_tripped = True
            self.get_logger().error('SIGURANTA: nicio veste de la lidar de %.1f s' % self.safety_timeout)
            self.send_stop('lidar fara date')
            self.status('stop,lidar fara date')

    def report(self):
        if self.clock.ready():
            self.get_logger().info(
                'telemetrie %d cadre, %d planuri trimise, CRC gresit %d, imprastierea ceasului %.1f ms'
                % (self.n_tele, self.n_plan, self.reader.crc_errors, self.clock.spread() * 1e3))

    # ------------------------------------------------------------------
    def rx_loop(self):
        while rclpy.ok():
            try:
                chunk = self.ser.read(512)
            except serial.SerialException as exc:
                self.get_logger().error('Citire seriala esuata (cablul?): %s' % exc)
                self.streaming = False
                self.status('eroare,serial')
                return
            if not chunk:
                continue
            now = time.time()
            for kind, data in self.reader.feed(chunk):
                if kind == 'text':
                    self.on_text(data)
                elif data and data[0] == P.MSG_TELE:
                    try:
                        tl = P.unpack_tele(data)
                    except ValueError as exc:
                        self.get_logger().warn('Telemetrie invalida: %s' % exc)
                        continue
                    self.on_tele(now, tl)

    def on_text(self, line):
        self.get_logger().info('ESP32: %s' % line)
        if line.startswith('STREAM,start'):
            self.streaming = True
            self.want_stream = False
            self.plan_seen = False
            self.status('stream')
        elif line.startswith('STREAM,stop'):
            self.streaming = False
            self.want_stream = False
            self.plan_seen = False
            self.status('stop,' + line.split(',', 2)[2] if line.count(',') >= 2 else 'stop')
            if 'niciun plan' in line:
                # Iesit la pornire, inainte de primul plan (MPC-ul inca porneste): reintru.
                self.start_stream(reset=False)

    def on_tele(self, now, tl):
        self.n_tele += 1
        self.clock.add(now, tl['t_send_us'])
        if not self.clock.ready():
            return
        t_pose = self.clock.host_of(tl['t_pose_us'], tl['t_send_us'])
        sec = int(t_pose)
        stamp = rclpy.time.Time(seconds=sec, nanoseconds=int((t_pose - sec) * 1e9)).to_msg()

        x, y, h = tl['pose']
        vx, vy, w = tl['twist']                     # cadrul terenului
        self.h_cont = h if self.h_cont is None else self.h_cont + wrap_pi(h - self.h_cont)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.orientation = yaw_to_quaternion(h)
        # nav_msgs/Odometry: viteza e in cadrul robotului (child_frame_id)
        c, s = math.cos(h), math.sin(h)
        odom.twist.twist.linear.x = float(c * vx + s * vy)
        odom.twist.twist.linear.y = float(-s * vx + c * vy)
        odom.twist.twist.angular.z = float(w)
        self.odom_pub.publish(odom)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = float(x)
            tf.transform.translation.y = float(y)
            tf.transform.rotation = yaw_to_quaternion(h)
            self.tf_broadcaster.sendTransform(tf)

        js = JointState()
        js.header.stamp = stamp
        js.name = list(WHEEL_NAMES)
        js.velocity = [float(r) * 2.0 * math.pi / 60.0 for r in tl['rpm']]   # rad/s
        self.wheel_pub.publish(js)

        ref = PoseStamped()
        ref.header = odom.header
        ref.pose.position.x, ref.pose.position.y = float(tl['ref'][0]), float(tl['ref'][1])
        ref.pose.orientation = yaw_to_quaternion(tl['ref'][2])
        self.ref_pub.publish(ref)

        st = tl['status']
        if st != self.last_status:
            self.get_logger().info('ESP32 stare: %s' % P.describe_status(st))
            self.last_status = st

        if self.log:
            self.log.write('%.4f,%d,%d,%d,%d,%s,%s,%s,%d\n' % (
                now, tl['seq'], st, tl['t_pose_us'], tl['t_send_us'],
                ','.join('%.5f' % v for v in tuple(tl['pose']) + tuple(tl['twist'])),
                ','.join('%.1f' % v for v in tl['rpm']),
                ','.join('%.5f' % v for v in tl['ref']), tl['bad_frames']))

    # ------------------------------------------------------------------
    def cleanup(self):
        try:
            with self.wlock:
                self.ser.write(P.pack_stop())
                self.ser.write(b'\x00x\n')
                self.ser.flush()
            time.sleep(0.2)
        except Exception:
            pass
        finally:
            self.ser.close()
            if self.log:
                self.log.close()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
