import math

from px4_adapter.domain.setpoints import SetpointCommand, SetpointConfig, SetpointManager, YawMode


def make_manager() -> SetpointManager:
    return SetpointManager(SetpointConfig(velocity_timeout_s=0.3))


def test_velocity_is_stored_in_ned():
    manager = make_manager()
    # walking east at 1 m/s in ENU is (north 0, east 1, down 0) in NED
    command = SetpointCommand(position_enu=(1.0, 2.0, 3.0), yaw_mode=YawMode.IGNORE, velocity_enu=(1.0, 0.0, 0.0))
    assert manager.apply(command, now_s=0.0)
    assert manager.current.velocity == (0.0, 1.0, -0.0)
    assert manager.current.position == (2.0, 1.0, -3.0)


def test_command_without_velocity_leaves_it_uncontrolled():
    manager = make_manager()
    manager.apply(SetpointCommand(position_enu=(1.0, 2.0, 3.0), yaw_mode=YawMode.IGNORE, velocity_enu=(1.0, 0.0, 0.0)), now_s=0.0)
    # a later command without velocity must not keep the old one (e.g. the mission stops sending it in LOST)
    manager.apply(SetpointCommand(position_enu=(1.0, 2.0, 3.0), yaw_mode=YawMode.IGNORE), now_s=0.1)
    assert manager.current.velocity is None


def test_nan_velocity_is_rejected():
    manager = make_manager()
    before = manager.current
    command = SetpointCommand(position_enu=(1.0, 2.0, 3.0), yaw_mode=YawMode.IGNORE, velocity_enu=(math.nan, 0.0, 0.0))
    assert not manager.apply(command, now_s=0.0)
    assert manager.current == before


def test_stale_velocity_is_dropped_but_position_and_yaw_kept():
    manager = make_manager()
    command = SetpointCommand(position_enu=(1.0, 2.0, 3.0), yaw_mode=YawMode.ANGLE, yaw_rad_enu=0.5,
                              velocity_enu=(1.0, 0.0, 0.0))
    manager.apply(command, now_s=0.0)
    kept = manager.current
    assert manager.tick(now_s=0.2).velocity is not None   # still fresh
    stale = manager.tick(now_s=0.4)
    assert stale.velocity is None
    assert stale.position == kept.position
    assert stale.yaw_rad == kept.yaw_rad
