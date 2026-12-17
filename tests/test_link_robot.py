import pytest

from xv21 import Link, Robot, SafetyError
from xv21.link import parse_table

from fake import CHARGER, DIGITAL_CLEAR, FakeClock, FakeTransport, scan_reply


def make(replies=None, floor=False):
    clock = FakeClock()
    t = FakeTransport(replies, clock)
    r = Robot(Link(t, now=clock.now), floor_confirmed=floor, sleep=clock.sleep, now=clock.now)
    return r, t, clock


def test_command_stops_at_ctrl_z_and_strips_echo():
    r, t, clock = make({"GetCharger": CHARGER})
    out = r.link.command("GetCharger")
    assert out.splitlines()[0] == "Label,Value"
    assert "GetCharger" not in out and "\x1a" not in out
    assert clock.t < 0.2          # did not wait for the idle fallback


def test_table_parse_ignores_multi_column_rows():
    t = parse_table("Label,Value\nVBattV,17.5\nComponent,Major,Minor\n")
    assert t == {"Label": "Value", "VBattV": "17.5"}


def test_battery_and_tripped():
    digital = DIGITAL_CLEAR.replace("LFRONTBIT,0", "LFRONTBIT,1")
    r, _, _ = make({"GetCharger": CHARGER, "GetDigitalSensors": digital})
    assert r.battery_volts() == pytest.approx(17.59)
    assert r.tripped() == ["LFRONTBIT"]
    assert r.tripped(ignore=("LFRONTBIT",)) == []


def test_halt_is_wheel_disable_then_enable():
    r, t, _ = make()
    r.halt()
    assert t.sent == ["SetMotor LWheelDisable RWheelDisable", "SetMotor LWheelEnable RWheelEnable"]


def test_drive_refused_without_floor_confirmation():
    r, t, _ = make()
    with r.test_mode():
        with pytest.raises(SafetyError):
            r.drive(100, 100, 100)
    assert not any("LWheelDist" in c for c in t.sent)


def test_drive_refused_outside_test_mode():
    r, t, _ = make(floor=True)
    with pytest.raises(SafetyError):
        r.drive(100, 100, 100)
    assert t.sent == []


def test_zero_move_is_not_a_stop():
    r, _, _ = make(floor=True)
    with r.test_mode():
        with pytest.raises(ValueError):
            r.drive(0, 0, 100)


def test_test_mode_always_restores_even_on_error():
    r, t, _ = make({"SetLDSRotation": ""}, floor=True)
    with pytest.raises(RuntimeError):
        with r.test_mode():
            r.lidar_start()
            r.drive(200, 200, 100)
            raise RuntimeError("boom")
    tail = t.sent[-4:]
    assert tail == ["SetMotor LWheelDisable RWheelDisable", "SetMotor LWheelEnable RWheelEnable",
                    "SetLDSRotation Off", "TestMode Off"]
    assert not r.in_test_mode and not r.lidar_on


def test_lidar_ready_ignores_early_scans_and_warmup():
    # first 3 s: warm-up rows; after that: clean. Ready only after >= 5 s and 2 clean scans.
    state = {}

    def scan(_cmd):
        warm = clock.t < 3
        return scan_reply(err=lambda a: "8050" if warm else "0")

    r, t, clock = make({"GetLDSScan": scan})
    state["clock"] = clock
    with r.test_mode():
        r.lidar_start()
        s = r.wait_lidar_ready()
    assert s is not None and s.warming == 0
    assert clock.t >= 5.0


def test_lidar_ready_times_out_when_always_warming():
    r, _, clock = make({"GetLDSScan": lambda c: scan_reply(err=lambda a: "8080")})
    with r.test_mode():
        r.lidar_start()
        assert r.wait_lidar_ready(timeout=8) is None


def test_guarded_move_halts_on_contact():
    hits = iter([DIGITAL_CLEAR, DIGITAL_CLEAR, DIGITAL_CLEAR.replace("RSIDEBIT,0", "RSIDEBIT,1")])
    r, t, _ = make({"GetDigitalSensors": lambda c: next(hits, DIGITAL_CLEAR)}, floor=True)
    with r.test_mode():
        got = r.guarded_move(300, 300, 100)
    assert got == ["RSIDEBIT"]
    i = t.sent.index("SetMotor LWheelDist 300 RWheelDist 300 Speed 100")
    assert "SetMotor LWheelDisable RWheelDisable" in t.sent[i:]


def test_guarded_move_refuses_when_already_tripped():
    r, t, _ = make({"GetDigitalSensors": DIGITAL_CLEAR.replace("LSIDEBIT,0", "LSIDEBIT,1")}, floor=True)
    with r.test_mode():
        with pytest.raises(SafetyError):
            r.guarded_move(300, 300, 100)
    assert not any("LWheelDist" in c for c in t.sent)
