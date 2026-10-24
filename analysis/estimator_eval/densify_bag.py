#!/usr/bin/env python3
"""Proxy for real-sized scans: copy a sim bag, merging each lidar scan with the previous one (about 2 x the points, the real XT32 gives ~128k vs 64k in sim).
Only meaningful for timing, and only where the robot is (nearly) at rest.  usage: densify_bag.py IN_BAG OUT_BAG [lidar topic]"""
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2

src, dst = sys.argv[1], sys.argv[2]
topic = sys.argv[3] if len(sys.argv) > 3 else '/j100_0000/sensors/lidar3d_0/points'
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=src, storage_id=''), rosbag2_py.ConverterOptions('', ''))
wr = rosbag2_py.SequentialWriter()
wr.open(rosbag2_py.StorageOptions(uri=dst, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
for t in rd.get_all_topics_and_types():
    wr.create_topic(t)
prev = None
n = 0
while rd.has_next():
    name, raw, ts = rd.read_next()
    if name == topic:
        m = deserialize_message(raw, PointCloud2)
        own = bytes(m.data)
        if prev is not None and len(prev) % m.point_step == 0:
            m.data = prev + own
            if m.height > 1:
                m.height *= 2
            else:
                m.width *= 2
            m.row_step = m.width * m.point_step
            raw = serialize_message(m)
            n += 1
        prev = own
    wr.write(name, raw, ts)
print('merged scans:', n)
