#!/usr/bin/env python3
"""Show a binary x y z intensity PCD (map_3cm.pcd / map_2cm.pcd of light_products) in RViz, nothing to install.

usage (PC):  bash view_pcd.sh MAP.pcd          # starts this publisher and RViz with rviz/mapping_live.rviz
Publishes the cloud on /erdem_map/map (transient local, frame camera_init) and an identity TF so the fixed frame exists.
"""
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            k, _, v = line.partition(' ')
            header[k] = v
            if k == 'DATA':
                break
        fields = header['FIELDS'].split()
        if header['DATA'] != 'binary' or fields[:4] != ['x', 'y', 'z', 'intensity'] or header['SIZE'].split()[:4] != ['4'] * 4:
            raise SystemExit(f'unsupported PCD ({header.get("FIELDS")}, {header["DATA"]}); expected binary x y z intensity float32')
        n = int(header['POINTS'])
        data = np.frombuffer(f.read(n * 4 * len(fields)), dtype=np.float32).reshape(n, len(fields))
    return np.ascontiguousarray(data[:, :4])


def main():
    pts = read_pcd(sys.argv[1])
    rclpy.init()
    node = Node('view_pcd')
    q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(PointCloud2, '/erdem_map/map', q)
    pub_tf = node.create_publisher(TFMessage, '/tf_static', q)
    m = PointCloud2()
    m.header.frame_id = 'camera_init'
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 16, 16 * len(pts), True
    m.data = pts.tobytes()
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = 'camera_init', 'body'
    t.transform.rotation.w = 1.0
    pub_tf.publish(TFMessage(transforms=[t]))

    def tick():
        m.header.stamp = node.get_clock().now().to_msg()
        pub.publish(m)
    tick()
    node.create_timer(2.0, tick)
    node.get_logger().info(f'{sys.argv[1]}: {len(pts)} points (bounding box {np.round(pts[:, :3].min(0), 1).tolist()} .. {np.round(pts[:, :3].max(0), 1).tolist()} m)')
    rclpy.spin(node)


if __name__ == '__main__':
    main()
