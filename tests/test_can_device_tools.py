import struct

import pytest

from onero_sdk.can_bus import CanFrame
from onero_sdk.protocol import (
    PARAM_FRAME_ID,
    RegisterID,
    encode_get_id,
    encode_set_id,
)
from onero_sdk.tools.can_device import (
    CanDeviceTool,
    DeviceRole,
    DeviceStatus,
)


class FakeDeviceBus:
    def __init__(self, devices):
        self.devices = {device_id: dict(values) for device_id, values in devices.items()}
        self.sent = []
        self.closed = False
        self._responses = []

    def send(self, can_id, data):
        data = bytes(data)
        self.sent.append((can_id, data))
        if can_id != PARAM_FRAME_ID:
            return
        if len(data) == 4 and data[2] == 0xCC:
            device_id = data[0] | (data[1] << 8)
            if device_id in self.devices:
                self._responses.append(CanFrame(
                    device_id + 0x10,
                    bytes([device_id & 0x0F, 0, 0, 0x7F, 0xF7, 0xFF, 25, 25]),
                    8,
                ))
        elif len(data) == 8 and data[2] == 0x33:
            device_id = data[0] | (data[1] << 8)
            device = self.devices.get(device_id)
            if device is None:
                return
            reg_id = data[3]
            value = device.get(reg_id)
            if value is None:
                return
            payload = data[:4] + struct.pack("<I", value)
            self._responses.append(CanFrame(device_id + 0x10, payload, 8))
        elif data == encode_get_id():
            for device_id in sorted(self.devices):
                payload = bytes([0x55, device_id, device_id + 0x10, 0xAA])
                self._responses.append(CanFrame(PARAM_FRAME_ID, payload, 4))
        elif len(data) == 4 and data[0] == 0xAA and data[3] == 0x55:
            if len(self.devices) != 1:
                return
            old_id, device = next(iter(self.devices.items()))
            new_id = data[1]
            del self.devices[old_id]
            device[RegisterID.ESC_ID] = new_id
            device[RegisterID.MST_ID] = data[2]
            self.devices[new_id] = device

    def recv(self, timeout=0.01):
        return self._responses.pop(0) if self._responses else None

    def recv_until(self, target_id, timeout=0.05):
        for index, frame in enumerate(self._responses):
            if frame.arbitration_id == target_id:
                return self._responses.pop(index)
        return None

    def recv_batch(self, target_ids, timeout=0.05):
        result = {}
        for target_id in target_ids:
            frame = self.recv_until(target_id, timeout)
            if frame is not None:
                result[target_id] = frame
        return result

    def flush_rx(self):
        self._responses.clear()

    def close(self):
        self.closed = True


def device_values(device_id, *, hw=3, sw=42, sub=1, serial=1000):
    return {
        RegisterID.ESC_ID: device_id,
        RegisterID.MST_ID: device_id + 0x10,
        RegisterID.HW_VER: hw,
        RegisterID.SW_VER: sw,
        RegisterID.SUB_VER: sub,
        RegisterID.SN: serial,
    }


def test_management_id_frames_validate_associated_ids():
    assert encode_get_id() == bytes([0x55, 0x00, 0x00, 0xAA])
    assert encode_set_id(0x03) == bytes([0xAA, 0x03, 0x13, 0x55])
    with pytest.raises(ValueError, match="associated"):
        encode_set_id(0x03, 0x14)


def test_diagnose_arm_reads_all_required_devices_and_versions():
    bus = FakeDeviceBus({
        index: device_values(index, sw=40 + index, serial=1000 + index)
        for index in range(1, 8)
    })
    tool = CanDeviceTool(bus=bus)

    report = tool.diagnose_arm(model="A1R", include_gripper="auto")

    assert report.required_devices_ok is True
    assert report.gripper_present is False
    assert [device.role for device in report.devices[:7]] == [
        DeviceRole.J1, DeviceRole.J2, DeviceRole.J3, DeviceRole.J4,
        DeviceRole.J5, DeviceRole.J6, DeviceRole.J7,
    ]
    assert report.devices[2].firmware.software == 43
    assert report.devices[2].serial_number == 1003
    assert report.devices[7].status == DeviceStatus.NOT_INSTALLED
    tool.close()
    assert bus.closed is False


def test_diagnose_arm_reports_missing_required_motor():
    bus = FakeDeviceBus({
        index: device_values(index) for index in range(1, 8) if index != 4
    })
    report = CanDeviceTool(bus=bus).diagnose_arm(model="A1L")

    assert report.required_devices_ok is False
    assert report.devices[3].role == DeviceRole.J4
    assert report.devices[3].status == DeviceStatus.TIMEOUT


def test_change_device_id_is_dry_run_until_confirmed_and_verifies_serial():
    bus = FakeDeviceBus({1: device_values(1, serial=9988)})
    tool = CanDeviceTool(bus=bus)

    dry_run = tool.change_device_id(1, 3)
    assert dry_run.applied is False
    assert 1 in bus.devices

    result = tool.change_device_id(1, 3, confirm=True)
    assert result.applied is True
    assert result.verified is True
    assert result.before.serial_number == result.after.serial_number == 9988
    assert 3 in bus.devices


def test_change_device_id_refuses_duplicate_management_responses():
    class DuplicateResponseBus(FakeDeviceBus):
        def send(self, can_id, data):
            super().send(can_id, data)
            if bytes(data) == encode_get_id() and self._responses:
                self._responses.append(self._responses[-1])

    bus = DuplicateResponseBus({1: device_values(1)})

    with pytest.raises(RuntimeError, match="exactly one management response"):
        CanDeviceTool(bus=bus).change_device_id(1, 3, confirm=True)


def test_change_device_id_refuses_non_isolated_bus():
    bus = FakeDeviceBus({1: device_values(1), 2: device_values(2)})
    tool = CanDeviceTool(bus=bus)

    with pytest.raises(RuntimeError, match="isolated"):
        tool.change_device_id(1, 3, confirm=True)


@pytest.mark.parametrize("serial", [None, 0])
def test_change_device_id_requires_unique_serial_for_confirmed_write(serial):
    bus = FakeDeviceBus({1: device_values(1, serial=serial)})
    tool = CanDeviceTool(bus=bus)

    dry_run = tool.change_device_id(1, 3)
    assert dry_run.applied is False
    with pytest.raises(RuntimeError, match="serial number"):
        tool.change_device_id(1, 3, confirm=True)


def test_change_device_id_same_id_is_an_idempotent_noop():
    bus = FakeDeviceBus({3: device_values(3, serial=9988)})
    tool = CanDeviceTool(bus=bus)

    result = tool.change_device_id(3, 3, confirm=True)

    assert result.applied is False
    assert result.verified is True
    assert result.reboot_required is False
    assert len([data for _, data in bus.sent if len(data) == 4 and data[0] == 0xAA]) == 0


def test_change_device_id_recognizes_firmware_that_applies_id_after_reboot():
    class DeferredIdBus(FakeDeviceBus):
        def send(self, can_id, data):
            raw = bytes(data)
            if len(raw) == 4 and raw[0] == 0xAA and raw[3] == 0x55:
                self.sent.append((can_id, raw))
                return
            super().send(can_id, raw)

    bus = DeferredIdBus({1: device_values(1, serial=9988)})

    result = CanDeviceTool(bus=bus).change_device_id(1, 7, confirm=True)

    assert result.applied is True
    assert result.after is None
    assert result.verified is False
    assert result.persisted is False
    assert result.reboot_required is True


def test_verified_change_does_not_claim_reboot_persistence():
    bus = FakeDeviceBus({1: device_values(1, serial=9988)})

    result = CanDeviceTool(bus=bus).change_device_id(1, 3, confirm=True)

    assert result.verified is True
    assert result.persisted is False
    assert result.reboot_required is True


def test_probe_rejects_non_positive_timeout_override():
    tool = CanDeviceTool(bus=FakeDeviceBus({1: device_values(1)}))

    with pytest.raises(ValueError, match="timeout"):
        tool.probe(1, timeout=0)


def test_prepare_replacement_uses_role_standard_id():
    bus = FakeDeviceBus({0x20: device_values(0x20, serial=777)})
    tool = CanDeviceTool(bus=bus)

    result = tool.prepare_replacement(
        DeviceRole.J6,
        current_device_id=0x20,
        confirm_isolated_device=True,
    )

    assert result.after.device_id == 0x06
    assert result.after.mst_id == 0x16
    assert result.after.serial_number == 777
