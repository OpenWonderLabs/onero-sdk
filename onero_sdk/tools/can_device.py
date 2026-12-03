"""Standalone CAN device diagnostics and replacement-device preparation.

This module intentionally does not depend on Arm or CanBackend.  It operates
on the device-management protocol only and never sends motion targets.
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from enum import Enum
from typing import Iterable, Optional

from ..can_bus import CanBus, CanTransport
from ..protocol import (
    MotorError,
    PARAM_FRAME_ID,
    RegisterID,
    associated_mst_id,
    decode_get_id,
    encode_get_feedback,
    encode_get_id,
    encode_read_param,
    encode_set_id,
)


class DeviceRole(str, Enum):
    J1 = "J1"
    J2 = "J2"
    J3 = "J3"
    J4 = "J4"
    J5 = "J5"
    J6 = "J6"
    J7 = "J7"
    GRIPPER = "gripper"
    UNKNOWN = "unknown"


class DeviceStatus(str, Enum):
    OK = "ok"
    MISSING = "missing"
    NOT_INSTALLED = "not_installed"
    TIMEOUT = "timeout"
    INVALID_RESPONSE = "invalid_response"
    ID_MISMATCH = "id_mismatch"
    DUPLICATE_RESPONSE = "duplicate_response"
    VERSION_UNREADABLE = "version_unreadable"


_ROLE_IDS = {
    DeviceRole.J1: 0x01,
    DeviceRole.J2: 0x02,
    DeviceRole.J3: 0x03,
    DeviceRole.J4: 0x04,
    DeviceRole.J5: 0x05,
    DeviceRole.J6: 0x06,
    DeviceRole.J7: 0x07,
    DeviceRole.GRIPPER: 0x08,
}
_REQUIRED_ROLES = tuple(
    role for role in DeviceRole if role.name.startswith("J")
)


@dataclass(frozen=True)
class FirmwareVersion:
    hardware: Optional[int]
    software: Optional[int]
    subversion: Optional[int]

    def display(self) -> str:
        values = (self.hardware, self.software, self.subversion)
        return ".".join("?" if value is None else str(value) for value in values)


@dataclass(frozen=True)
class CanDeviceInfo:
    role: DeviceRole
    device_id: int
    esc_id: int
    mst_id: int
    serial_number: Optional[int]
    firmware: FirmwareVersion
    status: DeviceStatus
    error: Optional[str] = None


@dataclass(frozen=True)
class ArmDiagnosticReport:
    channel: str
    model: str
    devices: tuple[CanDeviceInfo, ...]
    required_devices_ok: bool
    gripper_present: bool


@dataclass(frozen=True)
class ReplacementResult:
    role: DeviceRole
    before: CanDeviceInfo
    after: Optional[CanDeviceInfo]
    applied: bool
    persisted: bool
    verified: bool
    reboot_required: bool


class CanDeviceTool:
    """Read-only arm diagnostics plus isolated single-device ID changes."""

    def __init__(self, channel: Optional[str] = None, *,
                 bus: Optional[CanTransport] = None,
                 timeout: float = 0.1) -> None:
        if (channel is None) == (bus is None):
            raise ValueError("provide exactly one of channel or bus")
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        self._owns_bus = bus is None
        self._bus = bus if bus is not None else CanBus(channel)
        self._channel = channel or getattr(bus, "channel", type(bus).__name__)
        self._timeout = float(timeout)
        self._closed = False

    @staticmethod
    def role_device_id(role: DeviceRole | str) -> int:
        role = DeviceRole(role)
        if role not in _ROLE_IDS:
            raise ValueError(f"role {role.value!r} has no standard device ID")
        return _ROLE_IDS[role]

    def _read_uint(self, device_id: int, reg_id: RegisterID,
                   timeout: float) -> Optional[int]:
        self._bus.flush_rx()
        self._bus.send(PARAM_FRAME_ID, encode_read_param(device_id, int(reg_id)))
        frame = self._bus.recv_until(associated_mst_id(device_id), timeout=timeout)
        if frame is None or frame.dlc < 8 or len(frame.data) < 8:
            return None
        expected_prefix = bytes([
            device_id & 0xFF, (device_id >> 8) & 0xFF, 0x33, int(reg_id),
        ])
        if frame.data[:4] != expected_prefix:
            return None
        return struct.unpack("<I", frame.data[4:8])[0]

    def probe(self, device_id: int, *, role: DeviceRole = DeviceRole.UNKNOWN,
              timeout: Optional[float] = None) -> CanDeviceInfo:
        timeout = self._timeout if timeout is None else float(timeout)
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        expected_mst = associated_mst_id(device_id)
        esc_id = self._read_uint(device_id, RegisterID.ESC_ID, timeout)
        if esc_id is None:
            return CanDeviceInfo(
                role, device_id, device_id, expected_mst, None,
                FirmwareVersion(None, None, None), DeviceStatus.TIMEOUT,
                "device did not answer ESC_ID query",
            )
        mst_id = self._read_uint(device_id, RegisterID.MST_ID, timeout)
        if esc_id != device_id or mst_id != expected_mst:
            return CanDeviceInfo(
                role, device_id, int(esc_id), int(mst_id or -1), None,
                FirmwareVersion(None, None, None), DeviceStatus.ID_MISMATCH,
                f"reported ESC/MST IDs are {esc_id!r}/{mst_id!r}",
            )
        hw = self._read_uint(device_id, RegisterID.HW_VER, timeout)
        sw = self._read_uint(device_id, RegisterID.SW_VER, timeout)
        sub = self._read_uint(device_id, RegisterID.SUB_VER, timeout)
        serial = self._read_uint(device_id, RegisterID.SN, timeout)
        status = DeviceStatus.OK
        error = None
        if hw is None or sw is None or sub is None:
            status = DeviceStatus.VERSION_UNREADABLE
            error = "one or more firmware-version registers did not respond"
        return CanDeviceInfo(
            role, device_id, esc_id, mst_id, serial,
            FirmwareVersion(hw, sw, sub), status, error,
        )

    def read_device_info(self, role: DeviceRole | str, *,
                         timeout: Optional[float] = None) -> CanDeviceInfo:
        role = DeviceRole(role)
        return self.probe(self.role_device_id(role), role=role, timeout=timeout)

    def diagnose_arm(self, model: str, *,
                     include_gripper: bool | str = "auto",
                     timeout_per_device: Optional[float] = None,
                     ) -> ArmDiagnosticReport:
        model = str(model).upper()
        if model not in {"A1", "A1L", "A1R"}:
            raise ValueError("model must be A1, A1L, or A1R")
        if include_gripper not in (True, False, "auto"):
            raise ValueError("include_gripper must be True, False, or 'auto'")
        devices = [
            self.read_device_info(role, timeout=timeout_per_device)
            for role in _REQUIRED_ROLES
        ]
        if include_gripper is not False:
            gripper = self.read_device_info(
                DeviceRole.GRIPPER, timeout=timeout_per_device)
            if gripper.status == DeviceStatus.TIMEOUT and include_gripper == "auto":
                gripper = CanDeviceInfo(
                    gripper.role, gripper.device_id, gripper.esc_id,
                    gripper.mst_id, None, gripper.firmware,
                    DeviceStatus.NOT_INSTALLED, gripper.error,
                )
            devices.append(gripper)
        required_ok = all(
            device.status == DeviceStatus.OK
            for device in devices if device.role in _REQUIRED_ROLES
        )
        gripper_present = any(
            device.role == DeviceRole.GRIPPER
            and device.status not in {DeviceStatus.TIMEOUT, DeviceStatus.NOT_INSTALLED}
            for device in devices
        )
        if include_gripper is True:
            required_ok = required_ok and gripper_present and any(
                device.role == DeviceRole.GRIPPER
                and device.status == DeviceStatus.OK for device in devices
            )
        return ArmDiagnosticReport(
            self._channel, model, tuple(devices), required_ok, gripper_present)

    def _management_id_responses(self, timeout: float) -> list[tuple[int, int]]:
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        self._bus.flush_rx()
        self._bus.send(PARAM_FRAME_ID, encode_get_id())
        deadline = time.monotonic() + timeout
        responses: list[tuple[int, int]] = []
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            frame = self._bus.recv(timeout=remaining)
            if frame is None:
                break
            if (frame.arbitration_id != PARAM_FRAME_ID or frame.dlc != 4
                    or len(frame.data) < 4 or frame.data[0] != 0x55
                    or frame.data[3] != 0xAA):
                continue
            device_id, mst_id = decode_get_id(frame.data)
            if mst_id == associated_mst_id(device_id):
                responses.append((device_id, mst_id))
        return responses

    def discover(self, device_ids: Iterable[int] = range(1, 32), *,
                 timeout_per_device: float = 0.01) -> list[CanDeviceInfo]:
        found = []
        for device_id in device_ids:
            info = self.probe(device_id, timeout=timeout_per_device)
            if info.status != DeviceStatus.TIMEOUT:
                found.append(info)
        return found

    def _require_disabled(self, device_id: int, timeout: float) -> None:
        self._bus.flush_rx()
        self._bus.send(PARAM_FRAME_ID, encode_get_feedback(device_id))
        frame = self._bus.recv_until(associated_mst_id(device_id), timeout=timeout)
        if frame is None:
            raise RuntimeError("cannot verify that the isolated device is disabled")
        if frame.dlc != 8 or len(frame.data) < 8:
            raise RuntimeError("received malformed motor feedback while checking disabled state")
        if (frame.data[0] & 0x0F) != (device_id & 0x0F):
            raise RuntimeError("motor feedback identity does not match the target device")
        error = (frame.data[0] >> 4) & 0x0F
        if error != int(MotorError.DISABLED):
            raise RuntimeError(
                f"device must be disabled before changing ID (state=0x{error:X})"
            )

    def change_device_id(self, current_device_id: int, new_device_id: int, *,
                         confirm: bool = False, verify: bool = True,
                         scan_ids: Iterable[int] = range(0x00, 0xF0),
                         scan_timeout: float = 0.005) -> ReplacementResult:
        # Validation occurs through the association helper.
        associated_mst_id(current_device_id)
        associated_mst_id(new_device_id)
        allowed_ids = set(scan_ids)
        id_responses = [
            item for item in self._management_id_responses(
                max(self._timeout, scan_timeout))
            if item[0] in allowed_ids
        ]
        if len(id_responses) != 1 or id_responses[0][0] != current_device_id:
            raise RuntimeError(
                "ID changes require exactly one management response from the "
                "isolated target device"
            )
        before = self.probe(current_device_id, timeout=self._timeout)
        if before.status != DeviceStatus.OK:
            raise RuntimeError(f"device is not healthy: {before.status.value}")
        role = next(
            (role for role, value in _ROLE_IDS.items() if value == new_device_id),
            DeviceRole.UNKNOWN,
        )
        if new_device_id == current_device_id:
            return ReplacementResult(
                role, before, before, False, True, True, False)
        self._require_disabled(current_device_id, self._timeout)
        target = self.probe(new_device_id, timeout=scan_timeout)
        if target.status != DeviceStatus.TIMEOUT:
            raise RuntimeError(f"target device ID 0x{new_device_id:02X} is occupied")
        if not confirm:
            return ReplacementResult(
                role, before, None, False, False, False, True)
        if before.serial_number in (None, 0):
            raise RuntimeError(
                "cannot safely change ID because the device serial number is "
                "unreadable or not programmed"
            )
        self._bus.flush_rx()
        self._bus.send(PARAM_FRAME_ID, encode_set_id(new_device_id))
        after = self.probe(new_device_id, role=role, timeout=self._timeout) if verify else None
        verified = bool(
            after is not None
            and after.status == DeviceStatus.OK
            and after.serial_number == before.serial_number
            and after.firmware == before.firmware
        )
        if verified:
            # Immediate identity verification still does not prove that the
            # new ID survives a power cycle.
            return ReplacementResult(
                role, before, after, True, False, True, True)
        if verify:
            # Current motor firmware stores SET_ID for the next boot and keeps
            # answering on the old ID until power-cycled. Recognize that state
            # without claiming post-reboot persistence.
            old_after = self.probe(
                current_device_id, role=before.role, timeout=self._timeout)
            pending_reboot = bool(
                old_after.status == DeviceStatus.OK
                and old_after.serial_number == before.serial_number
                and old_after.firmware == before.firmware
            )
            if pending_reboot:
                return ReplacementResult(
                    role, before, None, True, False, False, True)
        return ReplacementResult(
            role, before, after, True, False, False, False)

    def prepare_replacement(self, role: DeviceRole | str, *,
                            current_device_id: Optional[int] = None,
                            confirm_isolated_device: bool = False,
                            verify: bool = True) -> ReplacementResult:
        role = DeviceRole(role)
        target_id = self.role_device_id(role)
        if current_device_id is None:
            found = self.discover(range(0x00, 0xF0), timeout_per_device=0.005)
            if len(found) != 1:
                raise RuntimeError(
                    "replacement preparation requires exactly one isolated device"
                )
            current_device_id = found[0].device_id
        result = self.change_device_id(
            current_device_id, target_id,
            confirm=confirm_isolated_device, verify=verify)
        return ReplacementResult(
            role, result.before, result.after, result.applied,
            result.persisted, result.verified, result.reboot_required)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._owns_bus:
            self._bus.close()

    def __enter__(self) -> "CanDeviceTool":
        return self

    def __exit__(self, *_args) -> None:
        self.close()
