"""sysid extra_topics (timing test on the floor records the raw XT32 cloud): default none, list parsed, slashes stripped."""
import rclpy

from erdem_treadmill_tools.sysid import REC_TOPICS, Sysid


def _node(args):
    rclpy.init(args=['--ros-args'] + args)
    n = Sysid()
    return n.extra_topics, n


def test_default_records_only_the_standard_topics():
    extra, n = _node([])
    try:
        assert extra == []
        assert 'sensors/lidar3d_0/points' not in REC_TOPICS
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_extra_topics_parsed():
    extra, n = _node(['-p', "extra_topics:=['/sensors/lidar3d_0/points', 'platform/odom']", '-p', 'dry_run:=true'])
    try:
        assert extra == ['sensors/lidar3d_0/points', 'platform/odom']
    finally:
        n.destroy_node()
        rclpy.shutdown()
