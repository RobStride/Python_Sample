"""
Bus definitions.
电机总线定义

This file contains the definitions of the RobstrideBus class, which wraps around the socket-can interface.
"""


from collections import deque
from dataclasses import dataclass
from functools import cached_property
import math
import struct
import time
from typing import TypeAlias

import can
import numpy as np
from tqdm import tqdm

from .table import (
    MODEL_MIT_POSITION_TABLE,
    MODEL_MIT_VELOCITY_TABLE,
    MODEL_MIT_TORQUE_TABLE,
    MODEL_MIT_KP_TABLE,
    MODEL_MIT_KD_TABLE,
)
from .protocol import CommunicationType, ParameterType


Value: TypeAlias = int | float


@dataclass
class Motor:
    id: int
    model: str


class RobstrideBus:
    """
    A RobstrideBus allows to efficiently read and write to the attached motors.
    """
    def __init__(
        self,
        channel: str,
        motors: dict[str, Motor],
        calibration: dict[str, dict] | None = None,
        bitrate: int = 1000000,
    ):
        self.channel = channel
        self.motors = motors
        self.calibration = calibration
        self.bitrate = bitrate

        if self.calibration:
            print(f"Using calibration: {self.calibration}")
        else:
            print("WARNING: No calibration provided")

        self.channel_handler = None
        self._comm_success: int
        self._no_error: int

        # host ID needs to be greater than actuator ID to achieve optimal performance
        # here we simply set it to the maximum possible value
        self.host_id = 0xFF
        # Single-reader bus. Preserve interleaved replies only until their
        # transaction expires or a new command targets the same motor.
        self._pending = deque(maxlen=64)

    def __len__(self):
        return len(self.motors)

    def __repr__(self):
        return (
            f"{self.__class__.__name__}(\n"
            f"    Channel: '{self.channel}',\n"
            f"    Motors: \n{self.motors},\n"
            ")',\n"
        )

    def __del__(self):
        if self.is_connected:
            self.disconnect()

    @cached_property
    def models(self) -> list[str]:
        return [m.model for m in self.motors.values()]

    @cached_property
    def ids(self) -> list[int]:
        return [m.id for m in self.motors.values()]

    @property
    def is_connected(self) -> bool:
        """bool: `True` if the underlying CAN bus is open."""
        return self.channel_handler is not None

    def connect(self, handshake: bool = True) -> None:
        """Open the serial port and initialise communication.
        """
        if self.is_connected:
            raise Exception(
                f"{self.__class__.__name__}('{self.channel}') is already connected. "
                f"Do not call `{self.__class__.__name__}.connect()` twice."
            )

        self._pending.clear()
        self.channel_handler = can.interface.Bus(
            interface="socketcan",
            channel=self.channel,
            bitrate=self.bitrate,
        )
        print(f"{self.__class__.__name__} connected.")

    def disconnect(self, disable_torque: bool = True) -> None:
        """Close the serial port (optionally disabling torque first).
        """
        if not self.is_connected:
            raise Exception(
                f"{self.__class__.__name__}('{self.channel}') is not connected. "
                f"Try running `{self.__class__.__name__}.connect()` first."
            )

        if disable_torque:
            for motor in self.motors:
                self.disable(motor)
            print("Torque disabled for all motors.")

        self.channel_handler.shutdown()
        self.channel_handler = None
        print(f"{self.__class__.__name__} disconnected.")

    @classmethod
    def scan_channel(cls, channel: str, start_id: int = 1, end_id: int = 255) -> dict[int, list[int]]:
        """Probe channel and list responding IDs.
        """
        bus = cls(channel, {})
        bus.connect(handshake=False)

        device_ids = {}

        for device_id in tqdm(range(start_id, end_id), desc="Scanning channel"):
            # print("\rTesting device ID:", device_id, end="")
            response = bus.ping_by_id(device_id, timeout=0.1)
            # print(f"Response: {response}")
            if response is not None:
                tqdm.write(f"Motors found for {device_id=}: {response}")
                device_ids[device_id] = list(response)

        bus.disconnect()
        return device_ids

    def read(self, motor: str, parameter_type: tuple[int, np.dtype, str]) -> Value:
        """Read a parameter from the motor.
        """
        device_id = self.motors[motor].id
        param_id, param_dtype, param_name = parameter_type

        data = struct.pack("<HHL", param_id, 0x00, 0x00)
        self.transmit(CommunicationType.READ_PARAMETER, self.host_id, device_id, data)
        response = self.receive_read_frame()

        match param_dtype:
            case np.uint8:
                value, _, _ = struct.unpack("<BBH", response)
            case np.int8:
                value, _, _ = struct.unpack("<bBH", response)
            case np.uint16:
                value, _ = struct.unpack("<hH", response)
            case np.int16:
                value, _ = struct.unpack("<hH", response)
            case np.uint32:
                value, = struct.unpack("<L", response)
            case np.int32:
                value, = struct.unpack("<l", response)
            case np.float32:
                value, = struct.unpack("<f", response)
            case _:
                raise ValueError(f"Unsupported parameter type of {param_name}: {param_dtype}")

        return value

    def write(self, motor: str, parameter_type: tuple[int, np.dtype, str], value: Value) -> None:
        """Write a value to a single motor's parameter.
        """
        device_id = self.motors[motor].id
        param_id, param_dtype, param_name = parameter_type

        match param_dtype:
            case np.uint8:
                value_buffer = struct.pack("<BBH", value, 0, 0)
            case np.int8:
                value_buffer = struct.pack("<bBH", value, 0, 0)
            case np.uint16:
                value_buffer = struct.pack("<HH", value, 0)
            case np.int16:
                value_buffer = struct.pack("<hH", value, 0)
            case np.uint32:
                value_buffer = struct.pack("<L", value)
            case np.int32:
                value_buffer = struct.pack("<l", value)
            case np.float32:
                value_buffer = struct.pack("<f", value)
            case _:
                raise ValueError(f"Unsupported parameter type of {param_name}: {param_dtype}")

        data = struct.pack("<HH", param_id, 0x00) + value_buffer

        self.transmit(CommunicationType.WRITE_PARAMETER, self.host_id, device_id, data)
        self.receive_status_frame(motor)

    # RobstrideMethods

    def transmit(
        self,
        communication_type: int,
        extra_data: int,
        device_id: int,
        data: bytes = b"\x00\x00\x00\x00\x00\x00\x00\x00",
    ):
        """
        Transmit data to the motor.
        Args:
            communication_type (int): Type of communication (通信类型).
            extra_data (int): Secondary data field (数据区 2).
            device_id (int): ID of the target actuator (目标地址).
            data (bytes): Primary data field (数据区 1).
        """

        assert (communication_type >= 0) and (communication_type <= 0x1F), "Communication type out of range"
        assert (extra_data >= 0) and (extra_data <= 0xFFFF), "Extra data out of range"
        assert (device_id > 0) and (device_id <= 0xFF), "Device ID out of range"
        assert len(data) <= 8, "Data length exceeds maximum size of 8 bytes"

        # build can fields
        ext_id = (communication_type << 24) | (extra_data << 8) | (device_id)
        dlc = len(data)

        frame = can.Message(
            arbitration_id=ext_id,
            is_extended_id=True,
            dlc=dlc,
            data=data,
        )

        self._pending = deque(
            (item for item in self._pending if (item[1][1] & 0xFF) != device_id),
            maxlen=self._pending.maxlen,
        )
        self.channel_handler.send(frame)

    def receive(self, timeout: float | None = None) -> tuple[int, int, int, bytes] | None:
        """Read a classic extended data frame. A timeout of zero polls once."""
        return self._receive_matching(lambda *_: True, timeout)

    def _receive_matching(self, matches, timeout: float | None = None, *, active_id=None):
        # A noisy bus must not restart the timeout on every unrelated frame.
        timeout = 0.1 if timeout is None else timeout
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("Expected a finite nonnegative timeout")
        now = time.monotonic()
        deadline = now + timeout
        for item in list(self._pending):
            arrival, response = item
            if now - arrival > 0.1:
                self._pending.remove(item)
            elif matches(*response):
                self._pending.remove(item)
                return response

        first = True
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0 and not (first and timeout == 0):
                return None
            first = False
            frame = self.channel_handler.recv(timeout=max(0.0, remaining))
            if frame is None:
                return None
            if (not frame.is_extended_id or getattr(frame, "is_remote_frame", False)
                    or getattr(frame, "is_error_frame", False) or getattr(frame, "is_fd", False)
                    or len(frame.data) != 8 or getattr(frame, "dlc", 8) != 8):
                continue
            identifier = int(frame.arbitration_id)
            response = (
                (identifier >> 24) & 0x1F, (identifier >> 8) & 0xFFFF,
                identifier & 0xFF, bytes(frame.data),
            )
            if matches(*response):
                return response
            kind, extra, dest, _ = response
            if (dest == self.host_id and kind in (CommunicationType.OPERATION_STATUS,
                                                  CommunicationType.FAULT_REPORT)
                    and (extra & 0xFF) != active_id and (extra & 0xFF) in self.ids):
                self._pending.append((time.monotonic(), response))

    def receive_status_frame(self, motor: str) -> tuple[float, float, float, float]:
        """
        Receives the response frame and update the status of the motor.

        Returns:
            tuple: (position, velocity, torque, temperature)
        """
        received_frame = self.receive(timeout=0.1)
        if not received_frame:
            raise RuntimeError(f"No response from the motor {motor}")
        communication_type, extra_data, host_id, data = received_frame

        model = self.motors[motor].model
        # unpack the extra data field
        # since we already pre-unpacked the extra data field out, the shifting
        # will be 8 less than the number specified in the datasheet
        # status_mode = (extra_data >> 14) & 0x03
        status_uncalibrated = (extra_data >> 13) & 0x01
        status_stall = (extra_data >> 12) & 0x01
        status_magnetic_encoder_fault = (extra_data >> 11) & 0x01
        status_overtemperature = (extra_data >> 10) & 0x01
        status_overcurrent = (extra_data >> 9) & 0x01
        status_undervoltage = (extra_data >> 8) & 0x01
        device_id = (extra_data >> 0) & 0xFF

        if status_uncalibrated:
            print(f"WARNING: {motor} is uncalibrated")
        if status_stall:
            print(f"WARNING: {motor} is stalled")
        if status_magnetic_encoder_fault:
            print(f"WARNING: {motor} has a magnetic encoder fault")
        if status_overtemperature:
            print(f"WARNING: {motor} is overtemperature")
        if status_overcurrent:
            print(f"WARNING: {motor} is overcurrent")
        if status_undervoltage:
            print(f"WARNING: {motor} is undervoltage")
        if device_id != self.motors[motor].id:
            print(f"WARNING: Invalid device ID, got {device_id}, expected {self.motors[motor].id}")

        assert (
            (communication_type in [CommunicationType.OPERATION_STATUS, CommunicationType.FAULT_REPORT])
        ), f"Invalid communication type, got {communication_type}"

        if communication_type == CommunicationType.FAULT_REPORT:
            fault_value, warning_value = struct.unpack("<LL", data)
            warning_motor_overtemperature = (warning_value >> 0) & 0x01
            fault_stall_current = (warning_value >> 14) & 0x01
            fault_encoder_uncalibrated = (fault_value >> 7) & 0x01
            fault_overvoltage = (fault_value >> 3) & 0x01
            fault_undervoltage = (fault_value >> 2) & 0x01
            fault_gate = (fault_value >> 1) & 0x01
            fault_motor_overtemperature = (fault_value >> 0) & 0x01

            if fault_motor_overtemperature:
                print(f"FAULT: {motor} overtemperature")
            if fault_gate:
                print(f"FAULT: {motor} drive gate fault")
            if fault_undervoltage:
                print(f"FAULT: {motor} undervoltage")
            if fault_overvoltage:
                print(f"FAULT: {motor} overvoltage")
            if fault_encoder_uncalibrated:
                print(f"FAULT: {motor} uncalibrated")
            if fault_stall_current:
                print(f"FAULT: {motor} stalled")
            if warning_motor_overtemperature:
                print(f"WARNING: {motor} overtemperature")
            raise RuntimeError(f"Received fault frame from {motor}: {data}")

        # unpack the data
        position_u16, velocity_u16, torque_i16, temperature_u16 = struct.unpack(">HHHH", data)

        # normalize the data
        position = (float(position_u16) / 0x7FFF - 1.) * MODEL_MIT_POSITION_TABLE[model]
        velocity = (float(velocity_u16) / 0x7FFF - 1.) * MODEL_MIT_VELOCITY_TABLE[model]
        torque = (float(torque_i16) / 0x7FFF - 1.) * MODEL_MIT_TORQUE_TABLE[model]
        temperature = float(temperature_u16) * 0.1
        return position, velocity, torque, temperature

    def receive_read_frame(self) -> bytes:
        """
        Receive a parameter read response from the motor.
        """
        communication_type, extra_data, host_id, data = self.receive()

        # unpack the extended ID
        assert communication_type == CommunicationType.READ_PARAMETER, (
            f"Invalid communication type, got {communication_type}"
        )

        return data[4:]

    def ping_by_id(self, device_id: int, timeout: float | None = None):
        """
        Ping the motor by ID.
        """
        self.transmit(CommunicationType.GET_DEVICE_ID, self.host_id, device_id)
        response = self.receive(timeout)
        if not response:
            return None
        communication_type, device_id, check, uuid = response
        print(f"ID: {device_id}, UUID: {uuid}")
        return device_id, uuid

    def read_id(self, motor: str, timeout: float | None = None):
        """
        Read the ID of the motor.
        """
        device_id = self.motors[motor].id
        response = self.ping_by_id(device_id, timeout)
        return response

    def _confirm_state(self, motor: str, expected_state: int) -> None:
        """Require a fresh, fault-free status from this motor before proceeding."""
        device_id = self.motors[motor].id

        def is_reply(kind, extra, host, data):
            if host != self.host_id or (extra & 0xFF) != device_id:
                return False
            if kind == CommunicationType.FAULT_REPORT:
                return True
            return kind == CommunicationType.OPERATION_STATUS and (
                bool(extra & 0x3F00) or (extra >> 14) == expected_state
            )

        response = self._receive_matching(is_reply, timeout=0.1, active_id=device_id)
        if response is None:
            raise RuntimeError(f"Motor {motor} did not confirm state {expected_state}")
        kind, extra, _, data = response
        if kind == CommunicationType.FAULT_REPORT:
            fault, warning = struct.unpack("<II", data)
            raise RuntimeError(
                f"Received fault frame from {motor}: "
                f"fault=0x{fault:08X}, warning=0x{warning:08X}"
            )
        if extra & 0x3F00:
            raise RuntimeError(f"Motor {motor} reported faults 0x{(extra >> 8) & 0x3F:02X}")

    def enable(self, motor: str):
        """
        Enable the motor.
        """
        device_id = self.motors[motor].id
        self.transmit(CommunicationType.ENABLE, self.host_id, device_id)
        self._confirm_state(motor, expected_state=2)

    def disable(self, motor: str):
        """
        Disable the motor.
        """
        device_id = self.motors[motor].id
        self.transmit(CommunicationType.DISABLE, self.host_id, device_id)
        self._confirm_state(motor, expected_state=0)

    def write_id(self, motor: str, new_id: int):
        """
        Write the ID of the motor.
        """
        device_id = self.motors[motor].id
        # Type-7 ID change uses the 16-bit extra field as:
        # high byte = new actuator ID, low byte = host ID.
        extra_data = (new_id << 8) | self.host_id
        self.transmit(CommunicationType.SET_DEVICE_ID, extra_data, device_id)
        response = self.receive()
        if not response:
            return None
        communication_type, extra_data, host_id, uuid = response
        new_device_id = (extra_data >> 8) & 0xFF
        print(f"new ID: {new_device_id}, UUID: {uuid}")

        self.motors[motor].id = new_id
        return new_device_id, uuid

    def write_operation_frame(
        self,
        motor: str,
        position: float,
        kp: float,
        kd: float,
        velocity: float = 0,
        torque: float = 0,
    ):
        """
        Send an MIT frame to the motor.

        Args:
            motor (str): Motor name.
            position (float): Target position of the motor.
            kp (float): Proportional gain.
            kd (float): Derivative gain.
            velocity (float): Feedforward velocity of the motor.
            torque (float): Feedforward torque of the motor.
        """
        device_id = self.motors[motor].id
        model = self.motors[motor].model

        if self.calibration:
            # convert to raw motor frame
            calibration = self.calibration[motor]
            position = position * calibration["direction"] + calibration["homing_offset"]
            velocity = velocity * calibration["direction"]
            torque = torque * calibration["direction"]

        position = np.clip(position, -MODEL_MIT_POSITION_TABLE[model], MODEL_MIT_POSITION_TABLE[model])
        position_u16 = int(((position / MODEL_MIT_POSITION_TABLE[model]) + 1.) * 0x7FFF)
        position_u16 = np.clip(position_u16, 0x0, 0xFFFF)
        velocity = np.clip(velocity, -MODEL_MIT_VELOCITY_TABLE[model], MODEL_MIT_VELOCITY_TABLE[model])
        velocity_u16 = int(((velocity / MODEL_MIT_VELOCITY_TABLE[model]) + 1.) * 0x7FFF)
        velocity_u16 = np.clip(velocity_u16, 0x0, 0xFFFF)
        kp = np.clip(kp, 0., MODEL_MIT_KP_TABLE[model])
        kp_u16 = int((kp / MODEL_MIT_KP_TABLE[model]) * 0xFFFF)
        kd = np.clip(kd, 0., MODEL_MIT_KD_TABLE[model])
        kd_u16 = int((kd / MODEL_MIT_KD_TABLE[model]) * 0xFFFF)
        torque_u16 = int((torque / MODEL_MIT_TORQUE_TABLE[model] + 1.) * 0x7FFF)
        torque_u16 = np.clip(torque_u16, 0x0, 0xFFFF)

        data = struct.pack(">HHHH", position_u16, velocity_u16, kp_u16, kd_u16)

        self.transmit(CommunicationType.OPERATION_CONTROL, torque_u16, device_id, data)

    def read_operation_frame(self, motor: str) -> tuple[float, float, float, float]:
        """
        Receive the MIT status frame from the motor.

        Returns:
            tuple: (position, velocity, torque, temperature)
        """
        # receive the status frame
        status = self.receive_status_frame(motor)
        position, velocity, torque, temperature = status

        if self.calibration:
            calibration = self.calibration[motor]
            position = (position - calibration["homing_offset"]) * calibration["direction"]
            velocity = velocity * calibration["direction"]
            torque = torque * calibration["direction"]
            temperature = temperature

        return position, velocity, torque, temperature

    def set_run_mode(self, motor: str, run_mode: int) -> None:
        """
        Set the motor's run mode.

        Per the RobStride manual, the mode must be switched while the motor
        is in the disabled (Reset) state. Callers should `disable` the motor
        before changing modes if it is currently running.

        Args:
            motor (str): Motor name registered with the bus.
            run_mode (int): One of
                0 = Operation control mode (MIT, default after power-up)
                1 = Position mode (PP, profile position)
                2 = Velocity mode
                3 = Current mode
                5 = Position mode (CSP, cyclic synchronous position)
        """
        assert run_mode in (0, 1, 2, 3, 5), f"Invalid run_mode: {run_mode}"
        self.write(motor, ParameterType.MODE, run_mode)

    def move_to_position_pp(
        self,
        motor: str,
        position: float,
        velocity_max: float | None = None,
        acceleration: float | None = None,
    ) -> None:
        """
        Command the motor to move to a target position using PP (profile
        position) mode. The motor must already be in run_mode = 1 and enabled.

        Per RobStride manual section 4.3.5, the recommended write order is:
            vel_max  -> acc_set -> loc_ref

        Args:
            motor (str): Motor name registered with the bus.
            position (float): Target absolute position, in rad.
            velocity_max (float | None): Profile maximum velocity in rad/s.
                If None, the value previously written to the motor is reused
                (factory default 10 rad/s).
            acceleration (float | None): Profile acceleration in rad/s^2.
                If None, the previously written value is reused (factory
                default 10 rad/s^2).
        """
        if velocity_max is not None:
            self.write(motor, ParameterType.PP_VELOCITY_MAX, float(velocity_max))
        if acceleration is not None:
            self.write(motor, ParameterType.PP_ACCELERATION_TARGET, float(acceleration))

        target = float(position)
        if self.calibration:
            calibration = self.calibration[motor]
            target = target * calibration["direction"] + calibration["homing_offset"]

        self.write(motor, ParameterType.POSITION_TARGET, target)

    def move_to_position_csp(
        self,
        motor: str,
        position: float,
        velocity_limit: float | None = None,
    ) -> None:
        """
        Command the motor to move to a target position using CSP (cyclic
        synchronous position) mode. The motor must already be in run_mode = 5
        and enabled.

        Per RobStride manual section 4.3.4, the recommended write order is:
            limit_spd -> loc_ref

        Args:
            motor (str): Motor name registered with the bus.
            position (float): Target absolute position, in rad.
            velocity_limit (float | None): Velocity limit in rad/s. If None,
                the previously written value is reused.
        """
        if velocity_limit is not None:
            self.write(motor, ParameterType.VELOCITY_LIMIT, float(velocity_limit))

        target = float(position)
        if self.calibration:
            calibration = self.calibration[motor]
            target = target * calibration["direction"] + calibration["homing_offset"]

        self.write(motor, ParameterType.POSITION_TARGET, target)

    def set_target_velocity(
        self,
        motor: str,
        velocity: float,
        acceleration: float | None = None,
        current_limit: float | None = None,
    ) -> None:
        """
        Command the motor to spin at a target velocity using velocity mode
        (run_mode = 2). The motor must already be in run_mode = 2 and enabled.

        Per RobStride manual section 4.3.3, the recommended write order is:
            limit_cur -> acc_rad -> spd_ref

        Args:
            motor (str): Motor name registered with the bus.
            velocity (float): Target velocity, in rad/s.
            acceleration (float | None): Velocity-mode acceleration in
                rad/s^2. If None, the previously written value is reused
                (factory default 20 rad/s^2).
            current_limit (float | None): Phase current limit in A. If None,
                the previously written value is reused.
        """
        if current_limit is not None:
            self.write(motor, ParameterType.CURRENT_LIMIT, float(current_limit))
        if acceleration is not None:
            self.write(motor, ParameterType.VEL_ACCELERATION_TARGET, float(acceleration))

        target = float(velocity)
        if self.calibration:
            calibration = self.calibration[motor]
            target = target * calibration["direction"]

        self.write(motor, ParameterType.VELOCITY_TARGET, target)

    def set_target_current(self, motor: str, iq: float) -> None:
        """
        Command the motor to track a target Iq current using current mode
        (run_mode = 3). The motor must already be in run_mode = 3 and enabled.

        WARNING: under no/low load, even a small Iq will accelerate the motor
        very quickly because there is no closed-loop velocity feedback in
        this mode. Always start from low values and write iq=0 before
        disabling.

        Args:
            motor (str): Motor name registered with the bus.
            iq (float): Target Iq current in A. Range -23 ~ +23 A
                (saturated by `limit_cur` if the latter is smaller).
        """
        target = float(iq)
        if self.calibration:
            calibration = self.calibration[motor]
            target = target * calibration["direction"]

        self.write(motor, ParameterType.IQ_TARGET, target)
