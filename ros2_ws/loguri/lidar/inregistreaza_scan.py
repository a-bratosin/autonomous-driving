"""Salveaza N scanari /scan intr-un .npz (unghiuri, distante, timp)."""
import sys, time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
out, n = sys.argv[1], int(sys.argv[2])
rclpy.init(); node = Node('inreg'); S = []
def cb(m):
    a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
    S.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, a.astype(np.float32), np.array(m.ranges, np.float32)))
node.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
t0 = time.time()
while len(S) < n and time.time() - t0 < 40: rclpy.spin_once(node, timeout_sec=0.1)
np.savez(out, t=np.array([s[0] for s in S]), a=np.array([s[1] for s in S], dtype=object), r=np.array([s[2] for s in S], dtype=object))
r = S[-1][2]; ok = np.isfinite(r) & (r > 0)
print('scanari', len(S), 'puncte/scanare', len(r), 'valide', ok.sum(), 'min %.2f max %.2f m' % (r[ok].min(), r[ok].max()))
