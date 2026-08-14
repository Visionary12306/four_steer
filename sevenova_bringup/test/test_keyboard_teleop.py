import pytest

from sevenova_bringup.keyboard_teleop import key_has_expired, velocity_for_key


@pytest.mark.parametrize(
    "key, expected",
    [
        ("w", (0.35, 0.0, 0.0)),
        ("s", (-0.35, 0.0, 0.0)),
        ("a", (0.0, 0.35, 0.0)),
        ("d", (0.0, -0.35, 0.0)),
        ("q", (0.0, 0.0, 0.8)),
        ("e", (0.0, 0.0, -0.8)),
    ],
)
def test_velocity_for_key(key, expected):
    assert velocity_for_key(key, 0.35, 0.8) == expected


def test_initial_keypress_uses_longer_timeout():
    assert not key_has_expired(10.74, 10.0, False, 0.75, 0.18)
    assert key_has_expired(10.75, 10.0, False, 0.75, 0.18)


def test_repeating_key_uses_release_timeout():
    assert not key_has_expired(10.17, 10.0, True, 0.75, 0.18)
    assert key_has_expired(10.181, 10.0, True, 0.75, 0.18)
