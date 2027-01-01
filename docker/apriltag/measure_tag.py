import math, time, statistics as st
import numpy as np, rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from apriltag_msgs.msg import AprilTagDetectionArray
DX, DY, DYAW = 0.0431, 0.0813, 0.0014  # base_footprint_docked, 2027-01-01 21:22

def q2R(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def R2q(R):
    w = math.sqrt(max(0, 1+R[0,0]+R[1,1]+R[2,2]))/2
    x = math.copysign(math.sqrt(max(0, 1+R[0,0]-R[1,1]-R[2,2]))/2, R[2,1]-R[1,2])
    y = math.copysign(math.sqrt(max(0, 1-R[0,0]+R[1,1]-R[2,2]))/2, R[0,2]-R[2,0])
    z = math.copysign(math.sqrt(max(0, 1-R[0,0]-R[1,1]+R[2,2]))/2, R[1,0]-R[0,1])
    return [x, y, z, w]

class M(Node):
    def __init__(s):
        super().__init__('measure_tag')
        s.b = Buffer(); s.l = TransformListener(s.b, s)
        s.det = []; s.bf = []; s.cam = []
        s.create_subscription(AprilTagDetectionArray, '/detections', s.cb, 10)
        s.create_timer(0.1, s.tick)
    def cb(s, m):
        for d in m.detections:
            c = d.corners
            side = st.mean([math.hypot(c[i].x-c[(i+1)%4].x, c[i].y-c[(i+1)%4].y) for i in range(4)])
            s.det.append((d.id, side, d.decision_margin))
    def tick(s):
        for frame, lst in (('base_footprint', s.bf), ('camera_rgb_optical_frame', s.cam)):
            try:
                t = s.b.lookup_transform(frame, 'dock_tag', rclpy.time.Time())
                ts = t.header.stamp.sec + t.header.stamp.nanosec*1e-9
                if lst and lst[-1][0] == ts:
                    continue
                tr = t.transform.translation; q = t.transform.rotation
                lst.append((ts, tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w))
            except Exception:
                pass

rclpy.init(); n = M(); t0 = time.time()
while time.time()-t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.05)
ids = {}
for d in n.det:
    ids.setdefault(d[0], []).append(d)
for k, v in ids.items():
    print('id', k, 'n', len(v), 'side_px', round(st.median([x[1] for x in v]), 1), 'margin', round(st.median([x[2] for x in v])))
for name, l in (('bf', n.bf), ('cam', n.cam)):
    if not l:
        print(name, 'no samples'); continue
    a = np.array(l)[:, 1:]
    med = np.median(a[:, :3], axis=0); sd = np.std(a[:, :3], axis=0)
    i = int(np.argmin(np.linalg.norm(a[:, :3]-med, axis=1))); q = a[i, 3:]
    print(name, 'n', len(l), 'med', np.round(med, 4).tolist(), 'std', np.round(sd, 4).tolist(), 'q', np.round(q, 5).tolist(), 'dist', round(float(np.linalg.norm(med)), 4))
    if name == 'bf':
        Rm = np.array([[math.cos(DYAW), -math.sin(DYAW), 0], [math.sin(DYAW), math.cos(DYAW), 0], [0, 0, 1]])
        p = Rm @ med + np.array([DX, DY, 0]); R = Rm @ q2R(*q)
        print('MAP_TO_DOCK_TAG', np.round(p, 4).tolist(), np.round(R2q(R), 5).tolist())
n.destroy_node(); rclpy.shutdown()
