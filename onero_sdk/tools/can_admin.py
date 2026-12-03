"""Command-line interface for standalone Onero CAN device maintenance."""

from __future__ import annotations

import argparse
import fcntl
import json
import os
import sys
import tempfile
from contextlib import contextmanager
from dataclasses import asdict

from ..exceptions import OneroConnectionError
from .can_device import CanDeviceTool, DeviceRole, DeviceStatus


@contextmanager
def _channel_lock(channel: str):
    safe_channel = "".join(c if c.isalnum() or c in "-_" else "_" for c in channel)
    path = os.path.join(tempfile.gettempdir(), f"onero-can-{safe_channel}.lock")
    handle = open(path, "w", encoding="utf-8")
    try:
        try:
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(
                f"another onero-can process is using channel {channel}"
            ) from exc
        handle.write(str(os.getpid()))
        handle.flush()
        yield
    finally:
        try:
            fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
        finally:
            handle.close()


def _int(value: str) -> int:
    try:
        return int(value, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid integer: {value}") from exc


def _role(value: str) -> DeviceRole:
    try:
        return DeviceRole(value.upper() if value.upper().startswith("J") else value.lower())
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            "role must be J1..J7 or gripper"
        ) from exc


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="onero-can", description="Onero CAN device diagnostics and maintenance")
    sub = parser.add_subparsers(dest="command", required=True)

    layout = sub.add_parser("layout", help="show the standard A1 CAN layout")
    layout.add_argument("--profile", default="a1", choices=["a1"])
    layout.add_argument("--json", action="store_true")

    diagnose = sub.add_parser("diagnose-arm", help="diagnose all A1 devices")
    diagnose.add_argument("--channel", default="can0")
    diagnose.add_argument("--model", required=True, choices=["A1", "A1L", "A1R"])
    diagnose.add_argument("--require-gripper", action="store_true")
    diagnose.add_argument("--no-gripper", action="store_true")
    diagnose.add_argument("--json", action="store_true")

    info = sub.add_parser("info", help="read one standard device role")
    info.add_argument("--channel", default="can0")
    info.add_argument("--role", required=True, type=_role)
    info.add_argument("--json", action="store_true")

    set_id = sub.add_parser("set-id", help="change one isolated device ID")
    set_id.add_argument("--channel", default="can0")
    set_id.add_argument("--id", required=True, type=_int, dest="current_id")
    set_id.add_argument("--new-id", required=True, type=_int)
    set_id.add_argument(
        "--confirm-isolated-device", "--confirm", action="store_true",
        dest="confirm_isolated_device",
        help="confirm that only the target device is connected (--confirm is an alias)",
    )
    set_id.add_argument("--json", action="store_true")

    replacement = sub.add_parser(
        "prepare-replacement", help="set an isolated replacement to a role ID")
    replacement.add_argument("--channel", default="can0")
    replacement.add_argument("--role", required=True, type=_role)
    replacement.add_argument("--current-id", type=_int)
    replacement.add_argument("--confirm-isolated-device", action="store_true")
    replacement.add_argument("--json", action="store_true")
    return parser


def _device_dict(device):
    data = asdict(device)
    data["role"] = device.role.value
    data["status"] = device.status.value
    return data


def _layout_rows():
    rows = []
    for index in range(1, 8):
        rows.append({
            "role": f"J{index}", "esc_id": index,
            "mst_id": index + 0x10, "required": True,
        })
    rows.append({
        "role": "gripper", "esc_id": 8,
        "mst_id": 0x18, "required": False,
    })
    return rows


def _print_layout(as_json: bool) -> None:
    rows = _layout_rows()
    if as_json:
        print(json.dumps(rows, indent=2))
        return
    print("ROLE     ESC_ID  MST_ID  REQUIRED")
    for row in rows:
        print(f"{row['role']:<8} 0x{row['esc_id']:02X}    "
              f"0x{row['mst_id']:02X}    {'yes' if row['required'] else 'no'}")


def _status_exit_code(status: DeviceStatus) -> int:
    if status == DeviceStatus.OK:
        return 0
    if status in {DeviceStatus.MISSING, DeviceStatus.NOT_INSTALLED,
                  DeviceStatus.TIMEOUT}:
        return 4
    if status in {DeviceStatus.ID_MISMATCH, DeviceStatus.DUPLICATE_RESPONSE}:
        return 5
    return 8


def _print_device(device, as_json: bool) -> None:
    if as_json:
        print(json.dumps(_device_dict(device), indent=2))
        return
    print(f"Role: {device.role.value}")
    print(f"ESC ID: 0x{device.esc_id:02X}")
    print(f"MST ID: 0x{device.mst_id:02X}")
    print(f"Firmware: {device.firmware.display()}")
    serial = "unavailable" if device.serial_number is None else device.serial_number
    print(f"Serial: {serial}")
    print(f"Status: {device.status.value}")
    if device.error:
        print(f"Error: {device.error}")


def _report_exit_code(report) -> int:
    failures = [
        device.status for device in report.devices
        if device.role.value.startswith("J") and device.status != DeviceStatus.OK
    ]
    if not failures:
        return 0
    return max((_status_exit_code(status) for status in failures), default=4)


def _print_report(report, as_json: bool) -> None:
    if as_json:
        print(json.dumps({
            "channel": report.channel,
            "model": report.model,
            "required_devices_ok": report.required_devices_ok,
            "gripper_present": report.gripper_present,
            "devices": [_device_dict(device) for device in report.devices],
        }, indent=2))
        return
    print("ROLE     ESC   MST   HW   SW   SUB  SERIAL      STATUS")
    for device in report.devices:
        fw = device.firmware
        serial = "-" if device.serial_number is None else str(device.serial_number)
        values = [fw.hardware, fw.software, fw.subversion]
        hw, sw, sub = ("-" if value is None else str(value) for value in values)
        print(f"{device.role.value:<8} 0x{device.esc_id:02X}  0x{device.mst_id:02X}  "
              f"{hw:<4} {sw:<4} {sub:<4} {serial:<11} {device.status.value.upper()}")
    print(f"Required devices: {'OK' if report.required_devices_ok else 'FAILED'}")


def _print_change(result, as_json: bool, target_id=None) -> None:
    if as_json:
        print(json.dumps({
            "role": result.role.value,
            "before": _device_dict(result.before),
            "after": None if result.after is None else _device_dict(result.after),
            "applied": result.applied,
            "persisted": result.persisted,
            "verified": result.verified,
            "reboot_required": result.reboot_required,
        }, indent=2))
        return
    print(f"Current: ID=0x{result.before.device_id:02X} "
          f"MST=0x{result.before.mst_id:02X} SN={result.before.serial_number}")
    target_id = result.after.device_id if result.after else (
        target_id if target_id is not None else (
            CanDeviceTool.role_device_id(result.role)
            if result.role != DeviceRole.UNKNOWN else None
        )
    )
    if target_id is not None:
        print(f"Target:  ID=0x{target_id:02X} MST=0x{target_id + 0x10:02X}")
    if not result.applied:
        print("No changes were made. Re-run with the confirmation option to apply.")
    elif result.verified:
        print("ID change is active in the current session; power-cycle and verify persistence.")
    elif result.reboot_required and result.after is None:
        print("ID change command sent. Power-cycle the device, then run info to verify it.")
    else:
        print("WARNING: the command may have applied, but verification failed.")


def main(argv=None, *, tool_factory=CanDeviceTool) -> int:
    args = _parser().parse_args(argv)
    if args.command == "layout":
        _print_layout(args.json)
        return 0
    if (args.command == "diagnose-arm" and args.require_gripper
            and args.no_gripper):
        print("--require-gripper and --no-gripper conflict", file=sys.stderr)
        return 2
    try:
        with _channel_lock(args.channel), tool_factory(args.channel) as tool:
            if args.command == "diagnose-arm":
                include = True if args.require_gripper else (
                    False if args.no_gripper else "auto")
                report = tool.diagnose_arm(args.model, include_gripper=include)
                _print_report(report, args.json)
                if report.required_devices_ok:
                    return 0
                return _report_exit_code(report)
            if args.command == "info":
                device = tool.read_device_info(args.role)
                _print_device(device, args.json)
                return _status_exit_code(device.status)
            if args.command == "set-id":
                if args.confirm_isolated_device:
                    print(
                        "WARNING: SET_ID is broadcast. Confirm that only the target "
                        f"device is connected to {args.channel}.",
                        file=sys.stderr,
                    )
                    old_role = next(
                        (row["role"] for row in _layout_rows()
                         if row["esc_id"] == args.current_id), None)
                    new_role = next(
                        (row["role"] for row in _layout_rows()
                         if row["esc_id"] == args.new_id), None)
                    if old_role != new_role:
                        print(
                            "WARNING: standard layout impact: "
                            f"{old_role or 'custom'} -> {new_role or 'custom'}.",
                            file=sys.stderr,
                        )
                result = tool.change_device_id(
                    args.current_id, args.new_id,
                    confirm=args.confirm_isolated_device)
                _print_change(result, args.json, target_id=args.new_id)
                return 0 if (not result.applied or result.verified
                             or (result.reboot_required and result.after is None)) else 7
            if args.command == "prepare-replacement":
                result = tool.prepare_replacement(
                    args.role, current_device_id=args.current_id,
                    confirm_isolated_device=args.confirm_isolated_device)
                _print_change(result, args.json)
                return 0 if (not result.applied or result.verified
                             or (result.reboot_required and result.after is None)) else 7
    except (OSError, OneroConnectionError) as exc:
        print(f"CAN interface error: {exc}", file=sys.stderr)
        return 3
    except (RuntimeError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 6
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
