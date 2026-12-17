import pytest

from xv21.cli import main


def test_get_refuses_non_read_commands(capsys):
    assert main(["get", "SetMotor", "LWheelDist", "100"]) == 2
    assert main(["get", "TestMode", "On"]) == 2


def test_move_refuses_without_on_floor(capsys):
    assert main(["move", "300"]) == 2
    assert "on the floor" in capsys.readouterr().err


np = pytest.importorskip("numpy")
pytest.importorskip("PIL")
from xv21.vision import H, W, FloorCheck  # noqa: E402


def floor_frame():
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = (170, 140, 100)          # a laminate-ish tan
    return img


def test_plain_floor_is_clear():
    fc = FloorCheck()
    img = floor_frame()
    fc.add_sample(img, (0, 100, W, H))
    free, _ = fc.check(img)
    assert free is None


def test_dark_object_in_path_is_seen():
    fc = FloorCheck()
    img = floor_frame()
    fc.add_sample(img, (0, 100, W, H))
    img[120:150, 140:180] = (20, 20, 20)       # a black object ahead, mid-frame
    free, blocks = fc.check(img)
    assert free is not None and 0 < free < 1000
    assert blocks


def test_thin_stripe_is_not_an_obstacle():
    fc = FloorCheck()
    img = floor_frame()
    fc.add_sample(img, (0, 100, W, H))
    img[130:132, :] = (20, 20, 20)             # a rug binding: wide but thin
    free, _ = fc.check(img)
    assert free is None
