import json

from onero_sdk.tools.can_admin import main
from onero_sdk.tools.can_device import (
    ArmDiagnosticReport,
    CanDeviceInfo,
    DeviceRole,
    DeviceStatus,
    FirmwareVersion,
    ReplacementResult,
)


class FakeTool:
    def __init__(self, channel):
        self.channel = channel

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        return None

    def diagnose_arm(self, model, include_gripper="auto"):
        devices = tuple(
            CanDeviceInfo(
                DeviceRole[f"J{index}"], index, index, index + 0x10,
                1000 + index, FirmwareVersion(3, 40 + index, 1),
                DeviceStatus.OK,
            ) for index in range(1, 8)
        )
        return ArmDiagnosticReport(self.channel, model, devices, True, False)

    def read_device_info(self, role):
        role = DeviceRole(role)
        device_id = int(role.value[1:]) if role.value.startswith("J") else 8
        return CanDeviceInfo(
            role, device_id, device_id, device_id + 0x10, 1234,
            FirmwareVersion(3, 42, 1), DeviceStatus.OK,
        )

    def change_device_id(self, current_id, new_id, confirm=False):
        before = CanDeviceInfo(
            DeviceRole.J3, current_id, current_id, current_id + 0x10,
            1234, FirmwareVersion(3, 42, 1), DeviceStatus.OK,
        )
        after = None if not confirm else CanDeviceInfo(
            DeviceRole.UNKNOWN, new_id, new_id, new_id + 0x10,
            1234, FirmwareVersion(3, 42, 1), DeviceStatus.OK,
        )
        return ReplacementResult(
            DeviceRole.UNKNOWN, before, after, confirm, confirm, confirm, not confirm)


def factory(channel):
    return FakeTool(channel)


def test_layout_command_lists_standard_roles(capsys):
    assert main(["layout"], tool_factory=factory) == 0
    output = capsys.readouterr().out
    assert "J1" in output
    assert "0x01" in output
    assert "gripper" in output
    assert "0x18" in output


def test_diagnose_arm_json_is_machine_readable(capsys):
    assert main([
        "diagnose-arm", "--channel", "can0", "--model", "A1R", "--json"
    ], tool_factory=factory) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["required_devices_ok"] is True
    assert data["devices"][2]["role"] == "J3"
    assert data["devices"][2]["firmware"]["software"] == 43


def test_info_has_human_readable_output_without_json(capsys):
    assert main([
        "info", "--channel", "can0", "--role", "J3"
    ], tool_factory=factory) == 0
    output = capsys.readouterr().out
    assert "Role: J3" in output
    assert "ESC ID: 0x03" in output
    assert not output.lstrip().startswith("{")


def test_conflicting_gripper_flags_return_cli_usage_error(capsys):
    assert main([
        "diagnose-arm", "--model", "A1R", "--require-gripper", "--no-gripper"
    ], tool_factory=factory) == 2
    assert "conflict" in capsys.readouterr().err


def test_set_id_is_dry_run_without_confirm(capsys):
    assert main([
        "set-id", "--channel", "can0", "--id", "0x03", "--new-id", "0x20"
    ], tool_factory=factory) == 0
    output = capsys.readouterr().out
    assert "No changes were made" in output
    assert "0x03" in output and "0x20" in output
