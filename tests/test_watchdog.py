"""Decision logic of the Pi-side watchdog. No ROS needed."""

from tb3_dreamer.robot_server.watchdog import STOP_EXIT, STOP_STALE, BatteryGuard, WatchdogLogic


def test_battery_low_must_last():
    g = BatteryGuard(min_voltage=11.0, below_for=10.0)
    assert not g.update(0.0, 11.4)
    assert not g.update(1.0, 10.9)          # a sag while accelerating starts the count
    assert not g.update(5.0, 11.1)          # back above: the count starts again
    assert not g.update(6.0, 10.9)
    assert not g.update(15.9, 10.8)
    assert g.update(16.0, 10.8)             # 10 s below since t=6
    assert not g.update(17.0, 10.7)         # fires once


def test_battery_ignores_wired_power_and_bad_readings():
    g = BatteryGuard(min_voltage=11.0, below_for=10.0, absent_below=5.0)
    for t in range(0, 60, 5):
        assert not g.update(float(t), 0.07)   # OpenCR on wired power, no battery: motors have no power anyway
    assert not g.update(60.0, float("nan"))
    assert not g.update(61.0, None)


def test_server_gone_stops_even_when_idle():
    w = WatchdogLogic(timeout=0.5)
    assert w.check(0.0, server_alive=True) is None
    assert w.check(0.1, server_alive=False) == STOP_EXIT


def test_silence_while_moving_fires_once():
    w = WatchdogLogic(timeout=0.5)
    w.on_cmd(1.0, 0.05, 0.0)
    assert w.check(1.4, server_alive=True) is None    # still fresh
    assert w.check(1.6, server_alive=True) == STOP_STALE
    assert w.check(1.7, server_alive=True) is None    # once per stall
    w.on_cmd(2.0, 0.0, 0.3)                           # commands resume
    assert w.check(2.6, server_alive=True) == STOP_STALE


def test_silence_while_stopped_is_fine():
    w = WatchdogLogic(timeout=0.5)
    w.on_cmd(1.0, 0.0, 0.0)
    assert w.check(5.0, server_alive=True) is None
    w = WatchdogLogic(timeout=0.5)                     # nothing seen yet
    assert w.check(5.0, server_alive=True) is None
