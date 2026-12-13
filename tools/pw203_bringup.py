#!/usr/bin/env python3
"""Turnkey PW203 bring-up after a reboot or power cycle.

    pw203_bringup.py            # bring the RAW service up (no-op if already up)
    pw203_bringup.py --status   # report the current stage only

Stages (each is skipped when already satisfied):
  1. RAW service already answering at DEVICE:5001 -> done.
  2. Camera in ordinary USB (UVC) mode -> tools/pw203_netmode.py switches it to
     temporary USB Ethernet (via tools/pw203_bootstrap_ssh.py).
  3. USB Ethernet gadget present -> make rndis_host own both interfaces. On this
     workstation cdc_subset often claims only the data interface and leaves the
     RNDIS control interface unbound, so HTTP/SSH never answer (docs note this).
  4. Bootstrap the temporary key-only SSH service on the resulting interface.
  5. Deploy the cached, checksum-verified RAM-only service (tools/deploy.py).
  6. Verify the RAW port.

If a stage stalls, the camera is re-enumerated in software through sysfs
(authorized 0 -> 1), the equivalent of a physical replug, and the sequence is
retried (bounded). Everything stays RAM-only on the camera; a power cycle
restores stock firmware. Requires non-interactive sudo for the host network and
driver-binding steps, exactly like the individual tools.
"""
import argparse
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
DEVICE_IP = "192.168.88.10"
RAW_PORT = 5001
NORMAL_ID = ("3564", "fefb")
NETWORK_ID = ("0525", "a4a2")
DEFAULT_KERNEL_BUILD = "/mnt/bulk_data/podbay-build/infinity6c-linux"
USB_DEVICES = Path("/sys/bus/usb/devices")


def log(message):
    print(f"[pw203-bringup] {message}", flush=True)


def raw_service_up(timeout=2.0):
    try:
        with socket.create_connection((DEVICE_IP, RAW_PORT), timeout=timeout):
            return True
    except OSError:
        return False


def usb_device(ids):
    for device in USB_DEVICES.iterdir():
        try:
            vendor = (device / "idVendor").read_text().strip().lower()
            product = (device / "idProduct").read_text().strip().lower()
        except OSError:
            continue
        if (vendor, product) == ids:
            return device
    return None


def run(command, check=True, timeout=600):
    log("$ " + " ".join(str(part) for part in command))
    return subprocess.run([str(part) for part in command], check=check, timeout=timeout)


def sudo_write(path, value):
    subprocess.run(["sudo", "-n", "tee", str(path)], input=value.encode(),
                   stdout=subprocess.DEVNULL, check=True, timeout=10)


def interfaces(device):
    """(name, class triple, bound driver) for each interface of a USB device."""
    result = []
    for interface in sorted(USB_DEVICES.glob(device.name + ":*")):
        try:
            triple = tuple((interface / name).read_text().strip()
                           for name in ("bInterfaceClass", "bInterfaceSubClass", "bInterfaceProtocol"))
        except OSError:
            continue
        driver = interface / "driver"
        result.append((interface.name, triple, driver.resolve().name if driver.exists() else None))
    return result


def ensure_rndis_binding(device):
    """Make rndis_host own the RNDIS control interface (02/02/ff) and its data interface."""
    current = interfaces(device)
    control = next((name for name, triple, _ in current if triple == ("02", "02", "ff")), None)
    if control is None:
        raise RuntimeError(f"no RNDIS control interface on {device.name}: {current}")
    if dict((name, driver) for name, _, driver in current).get(control) == "rndis_host":
        return
    run(["sudo", "-n", "modprobe", "rndis_host"])
    for name, _, driver in current:
        if driver and driver != "rndis_host":
            log(f"releasing {name} from {driver}")
            sudo_write(f"/sys/bus/usb/drivers/{driver}/unbind", name)
    sudo_write("/sys/bus/usb/drivers/rndis_host/bind", control)
    time.sleep(1.5)
    bound = dict((name, driver) for name, _, driver in interfaces(device))
    if bound.get(control) != "rndis_host":
        raise RuntimeError(f"rndis_host did not bind {control}: {bound}")


def network_interface(device, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for name, triple, _ in interfaces(device):
            net = USB_DEVICES / name / "net"
            if triple == ("02", "02", "ff") and net.is_dir():
                names = sorted(p.name for p in net.iterdir())
                if names:
                    return names[0]
        time.sleep(0.25)
    return None


def software_replug(device):
    """Re-enumerate the camera exactly like unplugging and replugging it."""
    log(f"software replug of USB device {device.name}")
    sudo_write(device / "authorized", "0")
    time.sleep(1.0)
    sudo_write(device / "authorized", "1")
    time.sleep(4.0)


def wait_for_camera(timeout=20.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for ids in (NETWORK_ID, NORMAL_ID):
            device = usb_device(ids)
            if device:
                return ids, device
        time.sleep(0.5)
    return None, None


def attempt(kernel_build):
    ids, device = wait_for_camera()
    if device is None:
        raise RuntimeError("camera not found on USB (neither UVC nor USB Ethernet mode)")
    if ids == NORMAL_ID:
        log("camera in UVC mode; switching to USB Ethernet")
        # The bootstrap switches mode, then usually fails its first HTTP probe
        # until the RNDIS binding below is fixed; that failure is expected.
        run([sys.executable, TOOLS / "pw203_bootstrap_ssh.py", "--accept-camera-bootstrap"],
            check=False, timeout=180)
        ids, device = wait_for_camera()
        if ids != NETWORK_ID:
            raise RuntimeError("camera did not re-enumerate in USB Ethernet mode")
    ensure_rndis_binding(device)
    interface = network_interface(device)
    if interface is None:
        raise RuntimeError("RNDIS bound but no network interface appeared")
    log(f"USB Ethernet interface {interface}")
    run([sys.executable, TOOLS / "pw203_bootstrap_ssh.py", "--accept-camera-bootstrap",
         "--interface", interface], timeout=180)
    run([sys.executable, TOOLS / "deploy.py", "--key", Path.home() / ".ssh/id_ed25519", "deploy",
         "--kernel-build", kernel_build, "--accept-camera-changes"], timeout=900)
    if not raw_service_up(timeout=5.0):
        raise RuntimeError("deploy finished but the RAW port does not answer")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--status", action="store_true", help="report the current stage and exit")
    parser.add_argument("--kernel-build", default=os.environ.get("PODBAY_KERNEL_BUILD", DEFAULT_KERNEL_BUILD))
    parser.add_argument("--replugs", type=int, default=2, help="maximum software replugs on a stalled stage")
    args = parser.parse_args()
    if raw_service_up():
        log(f"RAW service already up at {DEVICE_IP}:{RAW_PORT}")
        return 0
    if args.status:
        ids, device = wait_for_camera(timeout=0.1)
        mode = {NORMAL_ID: "UVC (needs bring-up)", NETWORK_ID: "USB Ethernet (needs SSH/deploy)"}.get(ids, "absent")
        log(f"camera {mode}" + (f"; interfaces {interfaces(device)}" if device else ""))
        return 1
    for round_index in range(args.replugs + 1):
        try:
            attempt(args.kernel_build)
            log(f"RAW service ready at {DEVICE_IP}:{RAW_PORT}")
            return 0
        except (RuntimeError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
            log(f"stage failed: {error}")
            if round_index == args.replugs:
                break
            _, device = wait_for_camera(timeout=5.0)
            if device is None:
                log("camera absent; waiting for it to reappear")
                time.sleep(5.0)
                continue
            software_replug(device)
    log("bring-up failed; see the stage error above (docs/ and README describe manual recovery)")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
