#!/usr/bin/env python3
"""Generate and verify 99-sp-vision-cameras.rules from configs/rk3588_sentry.yaml."""

import argparse
import difflib
import re
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = REPO_ROOT / "configs/rk3588_sentry.yaml"
DEFAULT_OUTPUT = REPO_ROOT / "deploy/udev/99-sp-vision-cameras.rules"
DEFAULT_SYSTEM_OUTPUT = Path("/etc/udev/rules.d/99-sp-vision-cameras.rules")

PORT_CHAIN_RE = re.compile(r"^\d+(?:\.\d+)*$")
CAMERA_VENDOR_ID = "0bda"
CAMERA_MODEL_ID = "5856"


def resolve_controller_and_chain(usb_port: str) -> Tuple[str, str]:
    """Parse '<bus_or_controller>-<port_chain>' into '(controller, port_chain)'."""
    if "-" not in usb_port:
        raise ValueError(f"Invalid usb_port '{usb_port}': expected '<prefix>-<port_chain>'")
    prefix, chain = usb_port.split("-", 1)
    if not prefix or not PORT_CHAIN_RE.match(chain):
        raise ValueError(f"Invalid usb_port '{usb_port}': malformed prefix or port chain")
    if prefix.isdigit():
        usb_sysfs = Path(f"/sys/bus/usb/devices/usb{prefix}")
        if not usb_sysfs.exists():
            raise ValueError(
                f"Cannot resolve USB controller for bus '{prefix}' in '{usb_port}': {usb_sysfs} missing"
            )
        controller = usb_sysfs.resolve().parent.name
        if not controller:
            raise ValueError(f"Empty controller name for {usb_sysfs}")
        return controller, chain
    return prefix, chain


def render_rules(config_path: Path) -> str:
    """Render udev rules text using config_path as the single source of truth."""
    data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Invalid YAML root in {config_path}")

    omni = data.get("omniperception")
    camera_keys = omni.get("camera_keys") if isinstance(omni, dict) else None
    if not isinstance(camera_keys, list) or not camera_keys:
        raise ValueError(f"omniperception.camera_keys must be a non-empty list in {config_path}")

    usb_cameras = data.get("usb_cameras")
    if not isinstance(usb_cameras, dict):
        raise ValueError(f"usb_cameras must be a mapping in {config_path}")

    seen_serials = {}
    seen_ports = {}
    lines: List[str] = [
        "# AUTO-GENERATED from configs/rk3588_sentry.yaml by deploy/udev/sync_camera_udev.py — DO NOT EDIT MANUALLY.",
        "# Edit usb_cameras.*.serial (or usb_port) in configs/rk3588_sentry.yaml, then run:",
        "#   ./deploy/udev/sync_camera_udev.py --install",
        "# Numbered USB cameras (clockwise from front-left: 1=左前, 2=右前, 3=右后, 4=左后).",
    ]

    for idx, key in enumerate(camera_keys, start=1):
        cam = usb_cameras.get(key)
        if not isinstance(cam, dict):
            raise ValueError(f"usb_cameras['{key}'] missing or invalid in {config_path}")
        raw_serial = cam.get("serial")
        raw_port = cam.get("usb_port")
        serial = raw_serial.strip() if isinstance(raw_serial, str) else ""
        usb_port = raw_port.strip() if isinstance(raw_port, str) else ""
        role = cam.get("role")
        if not serial and not usb_port:
            raise ValueError(
                f"usb_cameras['{key}'] requires a non-empty 'serial' or 'usb_port' string"
            )
        if not isinstance(role, str) or not role.strip():
            raise ValueError(f"usb_cameras['{key}'].role must be a non-empty string")
        role = role.strip()

        if serial:
            if serial in seen_serials:
                raise ValueError(
                    f"Duplicate serial '{serial}' between '{seen_serials[serial]}' and '{key}'"
                )
            seen_serials[serial] = key

        if usb_port:
            if usb_port in seen_ports:
                raise ValueError(
                    f"Duplicate usb_port '{usb_port}' between '{seen_ports[usb_port]}' and '{key}'"
                )
            seen_ports[usb_port] = key

        match_parts = ['SUBSYSTEM=="video4linux"']
        desc_parts = []
        if serial:
            match_parts.append(f'ENV{{ID_SERIAL_SHORT}}=="{serial}"')
            desc_parts.append(f"serial {serial}")
        else:
            match_parts.append(f'ENV{{ID_VENDOR_ID}}=="{CAMERA_VENDOR_ID}"')
            match_parts.append(f'ENV{{ID_MODEL_ID}}=="{CAMERA_MODEL_ID}"')

        if usb_port:
            controller, chain = resolve_controller_and_chain(usb_port)
            id_path = f"platform-{controller}-usb-0:{chain}:1.0"
            match_parts.append(f'ENV{{ID_PATH}}=="{id_path}"')
            desc_parts.append(f"USB {usb_port}")

        match_parts.extend([
            'ATTR{index}=="0"',
            'ENV{ID_V4L_CAPABILITIES}=="*:capture:*"',
            f'SYMLINK+="camera{idx}"',
        ])

        lines.append(f"# Camera {idx} ({role}, key={key}): {', '.join(desc_parts)}.")
        lines.append(", ".join(match_parts))

    return "\n".join(lines) + "\n"


def check_target(path: Path, expected: str) -> bool:
    """Compare a single target file with expected content; print unified diff if mismatched."""
    if not path.exists():
        print(f"[sync_camera_udev] Missing target file: {path}", file=sys.stderr)
        return False
    actual = path.read_text(encoding="utf-8")
    if actual == expected:
        return True
    diff = difflib.unified_diff(
        actual.splitlines(keepends=True),
        expected.splitlines(keepends=True),
        fromfile=str(path),
        tofile="<generated>",
    )
    sys.stderr.writelines(diff)
    return False


def run_sudo(cmd: List[str]) -> None:
    subprocess.run(["sudo", "-n", *cmd], check=True)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Sync 99-sp-vision-cameras.rules from YAML usb_cameras config."
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--system-output", type=Path, default=DEFAULT_SYSTEM_OUTPUT)
    parser.add_argument(
        "--install",
        action="store_true",
        help="Install generated rules to --system-output and reload udev (or check it with --check).",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Do not write; exit non-zero if target rule file(s) differ from config.",
    )
    args = parser.parse_args()

    expected = render_rules(args.config)

    if args.check:
        ok = check_target(args.output, expected)
        if args.install:
            ok = check_target(args.system_output, expected) and ok
        if ok:
            print("[sync_camera_udev] OK: udev rules match YAML config.")
            return 0
        print("[sync_camera_udev] DRIFT DETECTED: udev rules out of sync with YAML.", file=sys.stderr)
        return 1

    args.output.write_text(expected, encoding="utf-8")
    print(f"[sync_camera_udev] Wrote {args.output}")

    if args.install:
        run_sudo(["install", "-m", "644", str(args.output), str(args.system_output)])
        run_sudo(["udevadm", "control", "--reload-rules"])
        run_sudo(["udevadm", "trigger", "--subsystem-match=video4linux"])
        run_sudo(["udevadm", "settle"])
        print(f"[sync_camera_udev] Installed {args.system_output} and reloaded udev.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
