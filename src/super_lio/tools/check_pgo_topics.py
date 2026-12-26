#!/usr/bin/env python3
"""On a fresh SC_PGO.launch, replay once and verify frame coverage and map -> world -> imu."""
import argparse
import json
import subprocess
import threading
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage


def pose(p, q):
    return np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])


def compose(left, right):
    v, w = left[3:6], left[6]
    u, z = right[3:6], right[6]
    t = left[:3] + right[:3] + 2 * np.cross(v, w * right[:3] + np.cross(v, right[:3]))
    return np.r_[t, w * u + z * v + np.cross(v, u), w * z - v @ u]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('baseline', help='unmodified frontend TUM for this bag')
    parser.add_argument('--rate', default=1., type=float)
    parser.add_argument('--imu', default='/imu/data')
    parser.add_argument('--lidar', default='/velodyne_points')
    args = parser.parse_args()
    ref = np.loadtxt(args.baseline)
    data = {k: {} for k in ('lio', 'pgo', 'map_world', 'world_imu')}
    errors = []
    lock = threading.Lock()

    def receive(msg, name):
        with lock:
            for item in (msg.transforms if name == 'tf' else [msg]):
                frame = item.header.frame_id + '_' + item.child_frame_id
                key = frame if name == 'tf' else name
                if key not in data:
                    continue
                if name == 'tf':
                    p = pose(item.transform.translation, item.transform.rotation)
                else:
                    p = pose(item.pose.pose.position, item.pose.pose.orientation)
                    if frame != ('world_imu' if name == 'lio' else 'map_imu'):
                        errors.append('frame')
                stamp = item.header.stamp.to_nsec()
                if data[key] and stamp <= next(reversed(data[key])):
                    errors.append('timestamp')
                data[key][stamp] = p

    rospy.init_node('check_pgo_topics', anonymous=True)
    subscribers = [rospy.Subscriber(topic, cls, receive, callback_args=k,
                                    queue_size=1000, tcp_nodelay=True)
                   for topic, cls, k in [('/lio/odom', Odometry, 'lio'),
                                         ('/lio/pgo/odom', Odometry, 'pgo'),
                                         ('/tf', TFMessage, 'tf')]]
    for _ in range(150):
        if all(s.get_num_connections() for s in subscribers):
            break
        time.sleep(.1)
    else:
        raise RuntimeError('No connection to LIO or PGO')
    subprocess.run(['rosbag', 'play', '--quiet', '--wait-for-subscribers', '--queue', '500',
                    '-r', str(args.rate), args.bag, '--topics', args.imu, args.lidar],
                   timeout=90 + 2 * (ref[-1, 0] - ref[0, 0]) / args.rate, check=True)
    for _ in range(450):
        if all(len(v) >= len(ref) for v in data.values()):
            break
        time.sleep(.1)
    cloud = rospy.wait_for_message('/lio/pgo/map', PointCloud2, timeout=15.)
    path = rospy.wait_for_message('/lio/pgo/path', Path, timeout=10.)
    counts = {key: len(v) for key, v in data.items()}
    print(json.dumps(counts), flush=True)
    assert not errors and all(n == len(ref) for n in counts.values()), errors[:5]
    assert all(x.keys() == data['lio'].keys() for x in data.values())
    assert cloud.header.frame_id == path.header.frame_id == 'map'
    assert cloud.width * cloud.height > 0 and path.poses
    stamps = list(data['lio'])
    assert np.max(abs(np.array(stamps) * 1e-9 - ref[:, 0])) < 1.e-6
    actual = np.array(list(data['lio'].values()))
    baseline_error = np.max(np.linalg.norm(actual[:, :3] - ref[:, 1:4], axis=1))
    chain = np.array([compose(data['map_world'][s], data['world_imu'][s]) for s in stamps])
    pgo = np.array(list(data['pgo'].values()))
    chain_error = np.max(np.linalg.norm(chain[:, :3] - pgo[:, :3], axis=1))
    assert baseline_error < 1.e-5 and chain_error < 1.e-5
    assert np.all(abs((chain[:, 3:] * pgo[:, 3:]).sum(axis=1)) > 1.-1.e-6)
    print(json.dumps(dict(baseline_max_m=baseline_error, tf_max_m=chain_error,
                          path_poses=len(path.poses), map_points=cloud.width * cloud.height)))


if __name__ == '__main__':
    main()
