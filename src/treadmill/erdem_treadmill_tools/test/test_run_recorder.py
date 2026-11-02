import yaml

from erdem_treadmill_tools.bag_recorder import BagRecorder
from erdem_treadmill_tools.run_recorder import topics, watched


def test_standard_profile_has_no_raw_lidar_and_keeps_the_watched_topics():
    t = topics('r')
    assert '/r/sensors/lidar3d_0/points' not in t and '/treadmill/reference_cloud' not in t
    assert '/r/platform/safety_stop' in t and '/r/rc_teleop/cmd_vel' in t and '/r/platform/emergency_stop' in t


def test_levelling_profile_has_what_a_localizer_replay_needs():
    t = topics('r', profile='levelling')
    for name in ('/r/sensors/lidar3d_0/points', '/r/sensors/imu_0/data', '/r/tf', '/r/tf_static', '/treadmill/reference_cloud',
                 '/treadmill/lidar_pose', '/treadmill/estimate', '/r/platform/joint_states'):
        assert name in t, name
    assert '/r/tf' in topics('r', raw_lidar=True) and '/treadmill/reference_cloud' not in topics('r', raw_lidar=True)


def test_unknown_profile_refused():
    import pytest
    with pytest.raises(ValueError):
        topics('r', profile='x')


def test_watched_topics_are_recorded_best_effort(tmp_path):
    rec = BagRecorder(str(tmp_path / 'b'), topics('r'), watch_unpublished=watched('r'))
    cmd = rec.command()
    assert '--include-unpublished-topics' in cmd
    assert cmd[cmd.index('--qos-profile-overrides-path') + 1] == str(tmp_path / 'b') + '.qos.yaml'
    rec.write_qos_overrides()
    q = yaml.safe_load(open(str(tmp_path / 'b') + '.qos.yaml'))
    assert set(q) == {'/r/platform/safety_stop', '/r/rc_teleop/cmd_vel'}
    assert all(v['reliability'] == 'best_effort' and v['durability'] == 'volatile' for v in q.values())


def test_other_tools_keep_the_plain_command():
    cmd = BagRecorder('/tmp/b', ['/a']).command()
    assert '--include-unpublished-topics' not in cmd and '--qos-profile-overrides-path' not in cmd
