"""Install a reviewed package through the local Atlas USB maintenance interface."""
import os
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory
import time

import firmware
from windows_usb import connected_boards


CLI_NAME = "STM32_Programmer_CLI.exe"
DFU_WAIT_SECONDS = 25
DFU_REQUEST = {"flight": "@U1,DFU,FLIGHT*A4D9", "ground": "@U1,DFU,GROUND*9886"}
_SERIAL_WRITE = """
$ErrorActionPreference = 'Stop'
$port = [System.IO.Ports.SerialPort]::new($env:ATLAS_UPLOAD_COM, 115200)
try {
    $port.WriteTimeout = 2000
    $port.Open()
    $port.Write($env:ATLAS_UPLOAD_FRAME + [char]10)
} finally {
    # The board can detach immediately after receiving the frame.
    try { $port.Dispose() } catch [System.IO.IOException] {}
}
"""


def find_programmer():
    for variable in ("ProgramW6432", "ProgramFiles", "ProgramFiles(x86)"):
        base = os.environ.get(variable)
        if base:
            path = Path(base) / "STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin" / CLI_NAME
            if path.is_file():
                return path
    path = shutil.which(CLI_NAME)
    return Path(path) if path else None


def _output(data):
    text = (data or b"").decode("utf-8", errors="replace")
    return re.sub(r"\x1b\[[0-?]*[ -/]*[@-~]", "", text).replace("\r\n", "\n").strip()


def _run(args, *, timeout, log=None, env=None):
    try:
        result = subprocess.run(args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, timeout=timeout, env=env,
                                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except subprocess.TimeoutExpired as error:
        if log and error.output:
            log(_output(error.output))
        raise RuntimeError(f"{Path(args[0]).name} timed out after {timeout} seconds.") from error
    output = _output(result.stdout)
    if log and output:
        log(output)
    if result.returncode:
        detail = next((line.strip() for line in reversed(output.splitlines()) if line.strip()), "")
        raise RuntimeError(f"{Path(args[0]).name} exited with code {result.returncode}. {detail}")
    return output


def _check_programmer(programmer):
    if not programmer or not Path(programmer).is_file():
        raise ValueError("Install STM32CubeProgrammer and its USB DFU driver, or choose Locate programmer.")
    help_text = _run([programmer, "--help"], timeout=15)
    # Older releases accept USB indices but only implement 'sn' for ST-LINK.
    options = re.search(r"USB port optional parameters\s*:(.*?)(?:\n\s*\w+ port optional parameters|\Z)",
                        help_text, re.I | re.S)
    if not options or not re.search(r"\[sn\s*=", options[1], re.I):
        raise ValueError("This programmer lacks USB DFU serial selection. Install STM32CubeProgrammer 2.23 or newer.")


def _enter_dfu(board):
    if not re.fullmatch(r"COM[0-9]+", board.port) or board.role not in DFU_REQUEST:
        raise ValueError("Choose an Atlas application COM port.")
    powershell = Path(os.environ["SystemRoot"]) / "System32/WindowsPowerShell/v1.0/powershell.exe"
    env = dict(os.environ, ATLAS_UPLOAD_COM=board.port, ATLAS_UPLOAD_FRAME=DFU_REQUEST[board.role])
    try:
        _run([powershell, "-NoLogo", "-NoProfile", "-NonInteractive", "-Command", _SERIAL_WRITE],
             timeout=10, env=env)
    except (OSError, RuntimeError) as error:
        raise RuntimeError(f"Could not request update mode on {board.port}. Close the dashboard or serial "
                           f"terminal and refresh the board list. {error}") from error


def _programmer_port(listing, serial):
    """Resolve the current index by serial. USB1 can change after unplugging."""
    ports = {}
    for block in re.split(r"(?im)^\s*Device Index\s*:\s*", listing)[1:]:
        port = block.partition("\n")[0].strip().upper()
        number = re.search(r"(?im)^\s*Serial number\s*:\s*([a-z0-9]+)[ \t]*$", block)
        if not re.fullmatch(r"USB[0-9]+", port) or not number or port in ports:
            raise ValueError("CubeProgrammer returned an incomplete or ambiguous USB device list. Refresh and retry.")
        ports[port] = number[1].upper()
    matches = [port for port, number in ports.items() if number == serial]
    if len(matches) > 1:
        raise ValueError("Several DFU devices report the same serial. Connect only the intended board and refresh.")
    return matches[0] if matches else None


def _same_socket_or_serial(original, dfu):
    if original.location and dfu.location:
        return original.location == dfu.location
    return original.serial == dfu.serial


def _wait_for_dfu(programmer, selected, devices_before):
    previous = {board.serial for board in devices_before if board.role is None}
    deadline = time.monotonic() + DFU_WAIT_SECONDS
    while True:
        bootloaders = [board for board in connected_boards() if board.role is None]
        if selected.role is None:
            matches = [board for board in bootloaders if board == selected]
        else:
            # Some ROM versions use a different serial from the running application.
            matches = [board for board in bootloaders if board.serial not in previous
                       and _same_socket_or_serial(selected, board)]
        if len(matches) > 1:
            raise ValueError("USB identity is ambiguous. Connect only the intended board and refresh.")
        if matches:
            serial = matches[0].serial
            if sum(board.serial == serial for board in bootloaders) != 1:
                raise ValueError(f"Multiple bootloaders report serial {serial}. Connect only the intended board.")
            port = _programmer_port(_run([programmer, "-l", "usb"], timeout=10), serial)
            if port:
                return port, serial
        if time.monotonic() >= deadline:
            raise RuntimeError("Could not identify the selected board in DFU mode. Check board power, the USB "
                               "data cable and the STM32CubeProgrammer DFU driver. For older firmware, enter "
                               "factory DFU using the board guide, then refresh and select its serial.")
        time.sleep(0.4)


def _check_target(connection, serial):
    reported = re.search(r"(?im)^\s*(?:SN|Serial number)\s*:\s*([a-z0-9]+)[ \t]*$", connection)
    chip = re.search(r"(?im)^\s*Device ID\s*:\s*0x([a-f0-9]+)\b", connection)
    if not reported or reported[1].upper() != serial:
        raise ValueError("CubeProgrammer did not confirm the selected DFU serial. Refresh the board list.")
    if not chip or int(chip[1], 16) != 0x450:
        raise ValueError("CubeProgrammer did not identify the STM32H743 family (device ID 0x450). Check the board.")


def upload_package(package, root, board, programmer, expected_hex, require_current, log):
    """Write only the reviewed bytes. A failed or interrupted write is never retried."""
    report = firmware.describe_verified(package.manifest, root, expected_hex.strip() or None, require_current)
    if board.role and board.role != report["Role"]:
        raise ValueError("The connected board role differs from the reviewed package.")
    image = package.files[report["Image"]]
    if firmware.digest(image) != report["HexSha256"]:
        raise ValueError("The HEX bytes differ from the reviewed digest.")
    _check_programmer(programmer)
    devices = connected_boards()
    if devices.count(board) != 1:
        raise ValueError("The selected board changed or disconnected. Refresh and select it again.")
    with TemporaryDirectory(prefix="atlas-usb-") as directory:
        hex_path = Path(directory) / report["Image"]
        hex_path.write_bytes(image)
        if board.role:
            log(f"Requesting USB update mode on {board.port}.")
            _enter_dfu(board)
        log("Waiting for the selected STM32 bootloader and its USB driver.")
        port, serial = _wait_for_dfu(programmer, board, devices)
        connect = [programmer, "-c", f"port={port}", f"sn={serial}"]
        log(f"Checking the device family and DFU serial {serial} on {port}.")
        _check_target(_run(connect, timeout=20, log=log), serial)
        if require_current:
            firmware.describe_verified(package.manifest, root, expected_hex.strip() or None, True)
        log(f"Writing and verifying {report['Image']} on {serial}. Keep main power and USB connected.")
        try:
            output = _run([*connect, "-w", str(hex_path), "-v"], timeout=240, log=log)
            _check_target(output, serial)
            if not re.search(r"Download verified successfully|Verification successfully done, no data mismatch found",
                             output, re.I):
                raise RuntimeError("CubeProgrammer did not report successful verification.")
        except (OSError, ValueError, RuntimeError) as error:
            raise RuntimeError(f"Upload unverified. The installed image is unknown. {error}") from error
    return serial
