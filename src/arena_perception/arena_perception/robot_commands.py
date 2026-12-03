import struct

DRIVE_FORWARD = 'F'
DRIVE_BACKWARD = 'B'
TURN_LEFT = 'L'
TURN_RIGHT = 'R'
STOP = 'S'
SPEED = 'V'

# Mecanum robots only, see MECANUM_ONLY_COMMANDS
STRAFE_LEFT = 'Q'
STRAFE_RIGHT = 'E'
MECANUM_SPEED = 'M'

SHOULDER_UP = '+'
SHOULDER_DOWN = '-'
ELBOW_UP = 'X'
ELBOW_DOWN = 'H'
GRIPPER_OPEN = 'o'
GRIPPER_CLOSE = 'c'

DRIVE_COMMANDS = frozenset({
    DRIVE_FORWARD,
    DRIVE_BACKWARD,
    TURN_LEFT,
    TURN_RIGHT,
    STOP,
})

ARM_COMMANDS = frozenset({
    SHOULDER_UP,
    SHOULDER_DOWN,
    ELBOW_UP,
    ELBOW_DOWN,
    GRIPPER_OPEN,
    GRIPPER_CLOSE,
})

# Never send these to a robot unless the latest read on its current
# connection said drive=mecanum. Firmware from before mecanum support reads
# the speed bytes after M as commands (a strafe of 70 is the byte for F), and
# ignores Q and E, which leaves the robot on its last drive command.
MECANUM_ONLY_COMMANDS = frozenset({
    MECANUM_SPEED,
    STRAFE_LEFT,
    STRAFE_RIGHT,
})

# How a robot drives, as reading its command characteristic reports it
DRIVE_TANK = 'tank'
DRIVE_MECANUM = 'mecanum'
MECANUM_READ_VALUE = b'drive=mecanum'


def twist_to_drive_command(linear_x, angular_z, linear_threshold,
                           angular_threshold):
    if linear_x > linear_threshold:
        return DRIVE_FORWARD

    if linear_x < -linear_threshold:
        return DRIVE_BACKWARD

    if angular_z > angular_threshold:
        return TURN_LEFT

    if angular_z < -angular_threshold:
        return TURN_RIGHT

    return STOP


def twist_to_mecanum_drive_command(linear_x, linear_y, angular_z,
                                   linear_threshold, angular_threshold):
    # The same order as twist_to_drive_command, with sliding sideways
    # checked between driving and turning. A positive linear.y slides left.
    if linear_x > linear_threshold:
        return DRIVE_FORWARD

    if linear_x < -linear_threshold:
        return DRIVE_BACKWARD

    if linear_y > linear_threshold:
        return STRAFE_LEFT

    if linear_y < -linear_threshold:
        return STRAFE_RIGHT

    if angular_z > angular_threshold:
        return TURN_LEFT

    if angular_z < -angular_threshold:
        return TURN_RIGHT

    return STOP


def clamp_percent(value):
    return max(-100, min(100, int(round(value))))


def speed_command(forward_percent, turn_percent):
    # V followed by the forward speed and the turn as signed bytes, each a
    # percentage from -100 to 100. A positive turn turns left.
    return struct.pack(
        '<cbb',
        SPEED.encode('ascii'),
        clamp_percent(forward_percent),
        clamp_percent(turn_percent)
    )


def twist_to_speed_command(linear_x, angular_z, full_linear_speed,
                           full_angular_speed):
    return speed_command(
        100.0 * linear_x / full_linear_speed,
        100.0 * angular_z / full_angular_speed
    )


def mecanum_speed_command(forward_percent, strafe_percent, turn_percent):
    # M followed by the forward speed, the strafe and the turn as signed
    # bytes, each a percentage from -100 to 100. A positive strafe slides
    # left and a positive turn turns left.
    return struct.pack(
        '<cbbb',
        MECANUM_SPEED.encode('ascii'),
        clamp_percent(forward_percent),
        clamp_percent(strafe_percent),
        clamp_percent(turn_percent)
    )


def twist_to_mecanum_speed_command(linear_x, linear_y, angular_z,
                                   full_linear_speed, full_angular_speed):
    return mecanum_speed_command(
        100.0 * linear_x / full_linear_speed,
        100.0 * linear_y / full_linear_speed,
        100.0 * angular_z / full_angular_speed
    )


def requires_mecanum(command):
    # A drive command starts with its letter, so V followed by a speed of 77,
    # the byte for M, is still a V.
    return len(command) > 0 and chr(command[0]) in MECANUM_ONLY_COMMANDS


def parse_drive_type(read_value):
    # read_value is what reading the command characteristic returned, or
    # None if the read failed. Only exactly drive=mecanum means mecanum.
    # Everything else means tank: drive=tank, the empty answer from firmware
    # older than mecanum support, any other value, and a failed read.
    is_bytes = isinstance(read_value, (bytes, bytearray))

    if is_bytes and read_value == MECANUM_READ_VALUE:
        return DRIVE_MECANUM

    return DRIVE_TANK


def describe_drive_command(command):
    if len(command) == 3 and command[:1] == SPEED.encode('ascii'):
        _, forward, turn = struct.unpack('<cbb', command)
        return f'speed {forward}% forward, {turn}% turn'

    if len(command) == 4 and command[:1] == MECANUM_SPEED.encode('ascii'):
        _, forward, strafe, turn = struct.unpack('<cbbb', command)
        return (
            f'mecanum speed {forward}% forward, {strafe}% strafe, '
            f'{turn}% turn'
        )

    return command.decode('ascii')
