#!/usr/bin/env python3
"""Sends goals to IPC (instead of RViz '3D goal'), records the flight and the clearance to the forest map.
Prints '[forest] ...' summary lines and exits (required node -> roslaunch shuts down)."""
import json, os, time
import numpy as np
import rospy
from scipy.spatial import cKDTree
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


def load_pcd_xyz(path):
    b = open(path, 'rb').read()
    i = b.index(b'DATA'); j = b.index(b'\n', i) + 1
    hdr = b[:i].decode().split('\n')
    fields = [l for l in hdr if l.startswith('FIELDS')][0].split()[1:]
    n = int([l for l in hdr if l.startswith('POINTS')][0].split()[1])
    return np.frombuffer(b[j:], dtype=np.float32)[:n * len(fields)].reshape(n, len(fields))[:, :3].astype(np.float64)


class Monitor:
    def __init__(self):
        self.goals = [np.array([float(v) for v in g.split(',')]) for g in rospy.get_param('~goals').split(';')]
        self.timeout = float(rospy.get_param('~timeout', 90.0))
        pts = load_pcd_xyz(rospy.get_param('~pcd'))
        self.tree = cKDTree(pts)
        rospy.loginfo('[forest] map loaded: %d points', len(pts))
        self.samples = []   # t, x, y, z, vx, vy, vz
        self.goal_pub = rospy.Publisher('/goal', PoseStamped, queue_size=1, latch=True)
        rospy.Subscriber('/lidar_slam/odom', Odometry, self.odom_cb, queue_size=100)

    def odom_cb(self, m):
        p, v = m.pose.pose.position, m.twist.twist.linear
        self.samples.append((m.header.stamp.to_sec(), p.x, p.y, p.z, v.x, v.y, v.z))

    def send(self, g):
        msg = PoseStamped(); msg.header.frame_id = 'world'; msg.header.stamp = rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = g
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def run(self):
        while not rospy.is_shutdown() and len(self.samples) < 10:
            rospy.sleep(0.1)
        rospy.sleep(5.0)  # let the LiDAR simulator and planner warm up
        results = []
        for k, g in enumerate(self.goals):
            i0 = len(self.samples); t0 = rospy.get_time()
            self.send(g); reached = False
            while not rospy.is_shutdown() and rospy.get_time() - t0 < self.timeout:
                s = self.samples[-1]
                if np.linalg.norm(np.array(s[1:4]) - g) < 0.5 and np.linalg.norm(s[4:7]) < 0.5:
                    reached = True; break
                rospy.sleep(0.05)
            seg = np.array(self.samples[i0:])
            pos, vel = seg[:, 1:4], seg[:, 4:7]
            d, _ = self.tree.query(pos)
            speed = np.linalg.norm(vel, axis=1)
            res = dict(goal=g.tolist(), reached=reached, time_s=round(rospy.get_time() - t0, 2),
                       path_len_m=round(float(np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1))), 2),
                       max_speed=round(float(speed.max()), 2), avg_speed=round(float(speed.mean()), 2),
                       min_clearance_m=round(float(d.min()), 3),
                       time_below_0p25m_s=round(float(np.sum(np.diff(seg[:, 0])[d[1:] < 0.25])), 2),
                       min_z=round(float(pos[:, 2].min()), 2),
                       final_err_m=round(float(np.linalg.norm(pos[-1] - g)), 3))
            results.append(res)
            print('[forest] goal %d %s: %s' % (k, g.tolist(), json.dumps(res)), flush=True)
        out = os.environ.get('OUT_DIR', '/tmp')
        try:
            np.savetxt(os.path.join(out, 'forest_odom.csv'), np.array(self.samples), delimiter=',',
                       header='t,x,y,z,vx,vy,vz', comments='')
            json.dump(results, open(os.path.join(out, 'forest_results.json'), 'w'), indent=1)
        except Exception as e:
            print('[forest] could not save outputs: %s' % e)
        ok = all(r['reached'] for r in results)
        clear = all(r['min_clearance_m'] > 0.25 for r in results)
        print('[forest] clearance to full-resolution map always > 0.25 m (paper drone radius): %s'
              % ('yes' if clear else 'NO (see min_clearance_m / time_below_0p25m_s)'), flush=True)
        print('[forest] RESULT: %s (all goals reached)' % ('PASS' if ok else 'FAIL'), flush=True)


if __name__ == '__main__':
    rospy.init_node('forest_monitor')
    Monitor().run()
