import asyncio

from arena_perception import robot_commands

from bleak import BleakClient

# A write without response carries at most 20 bytes on a default BLE link,
# so arm commands waiting to be sent are capped well below that.
MAX_PENDING_ARM_COMMANDS = 8

# A robot that does not answer the drive type read in time is driven as tank.
DRIVE_TYPE_READ_TIMEOUT = 5.0


class BleRobotLink:

    def __init__(
        self,
        robot_id,
        device,
        characteristic_uuid,
        logger,
        radio_lock,
        on_connect_failed=None,
        on_drive_type=None,
        min_write_interval=0.05
    ):
        self.robot_id = robot_id
        self.device = device
        self.characteristic_uuid = characteristic_uuid
        self.logger = logger
        self.radio_lock = radio_lock
        self.on_connect_failed = on_connect_failed
        self.on_drive_type = on_drive_type
        self.min_write_interval = min_write_interval

        self.client = None
        self.running = True

        # A robot counts as tank until a read on its current connection says
        # drive=mecanum. Only then may it get M, Q or E.
        self.drive_type = robot_commands.DRIVE_TANK

        # BlueZ forgets a device shortly after it stops advertising, so a
        # handle from an old scan cannot be reconnected. This is set whenever
        # a scan sees the robot advertising, and cleared when connecting
        # fails, so the link waits for a fresh handle instead of retrying a
        # stale one forever.
        self.device_seen = asyncio.Event()
        self.device_seen.set()

        # Only the newest drive command matters, so a new one replaces any
        # that has not been sent yet. Arm commands each move a joint one
        # step, so they are kept and sent in order.
        self.pending_drive_command = None
        self.pending_arm_commands = bytearray()
        self.command_ready = asyncio.Event()

    @property
    def address(self):
        return self.device.address

    def update_device(self, device):
        self.device = device
        self.device_seen.set()

    def is_connected(self):
        return self.client is not None and self.client.is_connected

    def queue_drive_command(self, command):
        self.pending_drive_command = command
        self.command_ready.set()

    def queue_arm_command(self, command):
        if len(self.pending_arm_commands) >= MAX_PENDING_ARM_COMMANDS:
            return

        self.pending_arm_commands += command
        self.command_ready.set()

    async def write_pending_commands(self):
        while self.running:
            await self.command_ready.wait()
            self.command_ready.clear()

            # The robot runs every command in a write in order, so the drive
            # command and any arm commands go out together.
            payload = (self.checked_drive_command() or b'') \
                + bytes(self.pending_arm_commands)

            self.pending_drive_command = None
            self.pending_arm_commands.clear()

            if not payload:
                continue

            await self.write_command(payload)

            # Commands that arrive meanwhile are merged into the next write,
            # so a fast stick cannot queue writes faster than the radio sends
            # them.
            await asyncio.sleep(self.min_write_interval)

    def checked_drive_command(self):
        command = self.pending_drive_command

        if command is None or not robot_commands.requires_mecanum(command):
            return command

        if self.drive_type == robot_commands.DRIVE_MECANUM:
            return command

        # The node only sends these to a robot that said drive=mecanum, but
        # it hears about a disconnect a moment later than this link does, and
        # the robot may have been reflashed with firmware that would misread
        # them. Stopping is the safe thing to send instead.
        if self.is_connected():
            self.logger.warning(
                f'Robot {self.robot_id} has not said drive=mecanum on this '
                f'connection, sending S instead of {command!r}'
            )

        return robot_commands.STOP.encode('ascii')

    async def keep_connected(self):
        while self.running:
            if self.is_connected():
                await asyncio.sleep(1.0)
                continue

            await self.device_seen.wait()

            if await self.connect_once():
                continue

            self.device_seen.clear()

            if self.on_connect_failed is not None:
                self.on_connect_failed(self.robot_id)

    async def connect_once(self):
        async with self.radio_lock:
            self.logger.info(
                f'Connecting to robot {self.robot_id} at {self.address}'
            )

            client = BleakClient(
                self.device,
                disconnected_callback=self.on_disconnected
            )

            try:
                await client.connect()
            except Exception as error:
                self.logger.error(
                    f'Robot {self.robot_id} connection failed, waiting for '
                    f'it to advertise again: '
                    f'{str(error) or type(error).__name__}'
                )
                return False

        self.client = client

        self.logger.info(f'Connected to robot {self.robot_id}')

        await self.read_drive_type(client)
        return True

    async def read_drive_type(self, client):
        # Reading the command characteristic says how the robot drives.
        # Firmware from before mecanum support answers with nothing.
        try:
            read_value = await asyncio.wait_for(
                client.read_gatt_char(self.characteristic_uuid),
                DRIVE_TYPE_READ_TIMEOUT
            )
        except Exception as error:
            read_value = None
            self.logger.warning(
                f'Robot {self.robot_id} drive type could not be read, '
                f'driving it as tank: {str(error) or type(error).__name__}'
            )

        # If the robot dropped during the read, on_disconnected has already
        # reported it as tank, and the answer belongs to a closed connection.
        if self.client is not client or not client.is_connected:
            return

        drive_type = robot_commands.parse_drive_type(read_value)

        if read_value is not None:
            self.logger.info(
                f'Robot {self.robot_id} drive type read as '
                f'{bytes(read_value)!r}, driving it as {drive_type}'
            )

        self.set_drive_type(drive_type)

    def set_drive_type(self, drive_type):
        self.drive_type = drive_type

        if self.on_drive_type is not None:
            self.on_drive_type(self.robot_id, drive_type)

    def on_disconnected(self, client):
        self.logger.warning(f'Robot {self.robot_id} disconnected')
        self.client = None

        # A team may reflash the robot before it reconnects, so a drive
        # command still queued for this connection is dropped, and the robot
        # counts as tank until it is read again.
        self.pending_drive_command = None
        self.set_drive_type(robot_commands.DRIVE_TANK)

    async def write_command(self, command):
        if not self.is_connected():
            return False

        try:
            await self.client.write_gatt_char(
                self.characteristic_uuid,
                command,
                response=False
            )
            return True

        except Exception as error:
            self.logger.error(
                f'Robot {self.robot_id} rejected {command!r}: {error}'
            )
            return False

    async def shutdown(self):
        self.running = False
        self.command_ready.set()

        if not self.is_connected():
            return

        await self.write_command(b'S')

        try:
            await self.client.disconnect()
        except Exception as error:
            self.logger.error(
                f'Robot {self.robot_id} disconnect failed: {error}'
            )
