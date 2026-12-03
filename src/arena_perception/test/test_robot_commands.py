import struct

from arena_perception import robot_commands

import pytest


def mecanum_bytes(forward, strafe, turn):
    return b'M' + struct.pack('<bbb', forward, strafe, turn)


@pytest.mark.parametrize('linear_x, angular_z, expected', [
    (0.5, 0.0, 'F'),
    (-0.5, 0.0, 'B'),
    (0.0, 1.0, 'L'),
    (0.0, -1.0, 'R'),
    (0.0, 0.0, 'S'),
    (0.05, -0.05, 'S'),
    # Driving wins over turning
    (0.5, 1.0, 'F'),
])
def test_tank_letters(linear_x, angular_z, expected):
    assert robot_commands.twist_to_drive_command(
        linear_x, angular_z, 0.1, 0.1
    ) == expected


@pytest.mark.parametrize('linear_x, linear_y, angular_z, expected', [
    # Driving wins over sliding and turning
    (0.5, 0.5, 1.0, 'F'),
    (-0.5, -0.5, -1.0, 'B'),
    # Sliding wins over turning, and a positive linear.y slides left
    (0.0, 0.5, 1.0, 'Q'),
    (0.0, -0.5, -1.0, 'E'),
    # A slide within linear_threshold does not count
    (0.0, 0.05, 1.0, 'L'),
    (0.0, -0.05, -1.0, 'R'),
    (0.0, 0.0, 0.0, 'S'),
])
def test_mecanum_letters(linear_x, linear_y, angular_z, expected):
    assert robot_commands.twist_to_mecanum_drive_command(
        linear_x, linear_y, angular_z, 0.1, 0.1
    ) == expected


@pytest.mark.parametrize('value, expected', [
    (50, 50),
    (49.6, 50),
    (-0.4, 0),
    (100, 100),
    (150, 100),
    (-150, -100),
])
def test_clamp_percent(value, expected):
    assert robot_commands.clamp_percent(value) == expected


def test_speed_command_bytes():
    # V, then 50 and -30 as signed bytes. Tank robots get exactly these.
    assert robot_commands.speed_command(50, -30) == b'V\x32\xe2'


def test_twist_to_speed_command():
    # Half of full_linear_speed forward, and a full turn to the right
    assert robot_commands.twist_to_speed_command(
        0.25, -1.5, 0.5, 1.5
    ) == b'V\x32\x9c'


def test_mecanum_speed_command_bytes():
    # M, then 50, 70 and -30 as signed bytes. A strafe of 70 is the byte for
    # F, which is why older firmware must never get an M.
    command = robot_commands.mecanum_speed_command(50, 70, -30)

    assert command == b'M\x32\x46\xe2'
    assert command[2:3] == b'F'


def test_mecanum_speed_command_clamps():
    assert robot_commands.mecanum_speed_command(
        150, -150, 0.4
    ) == mecanum_bytes(100, -100, 0)


def test_twist_to_mecanum_speed_command_uses_linear_y_as_strafe():
    # A positive linear.y slides left, the same as a positive strafe
    assert robot_commands.twist_to_mecanum_speed_command(
        0.0, 0.25, 0.0, 0.5, 1.5
    ) == mecanum_bytes(0, 50, 0)

    assert robot_commands.twist_to_mecanum_speed_command(
        0.5, -0.5, 0.75, 0.5, 1.5
    ) == mecanum_bytes(100, -100, 50)


def test_mecanum_speed_without_strafe_matches_speed():
    speed = robot_commands.twist_to_speed_command(0.3, -0.6, 0.5, 1.5)
    mecanum = robot_commands.twist_to_mecanum_speed_command(
        0.3, 0.0, -0.6, 0.5, 1.5
    )

    assert mecanum == b'M' + speed[1:2] + b'\x00' + speed[2:3]


@pytest.mark.parametrize('command, expected', [
    (mecanum_bytes(0, 70, 0), True),
    (b'Q', True),
    (b'E', True),
    # A forward speed of 77 is the byte for M, but this is still a V
    (b'V\x4d\x00', False),
    (b'V\x32\xe2', False),
    (b'F', False),
    (b'B', False),
    (b'L', False),
    (b'R', False),
    (b'S', False),
    (b'', False),
])
def test_requires_mecanum(command, expected):
    assert robot_commands.requires_mecanum(command) == expected


@pytest.mark.parametrize('read_value, expected', [
    (b'drive=mecanum', 'mecanum'),
    # bleak returns a bytearray
    (bytearray(b'drive=mecanum'), 'mecanum'),
    (b'drive=tank', 'tank'),
    # Firmware from before mecanum support answers with nothing
    (b'', 'tank'),
    # The read failed
    (None, 'tank'),
    # Anything but exactly drive=mecanum
    (b'drive=mecanum\x00', 'tank'),
    (b'DRIVE=MECANUM', 'tank'),
    (b'mecanum', 'tank'),
    ('drive=mecanum', 'tank'),
])
def test_parse_drive_type(read_value, expected):
    assert robot_commands.parse_drive_type(read_value) == expected


@pytest.mark.parametrize('command, expected', [
    (b'V\x32\xe2', 'speed 50% forward, -30% turn'),
    (
        mecanum_bytes(50, 70, -30),
        'mecanum speed 50% forward, 70% strafe, -30% turn'
    ),
    (b'S', 'S'),
    (b'Q', 'Q'),
])
def test_describe_drive_command(command, expected):
    assert robot_commands.describe_drive_command(command) == expected
