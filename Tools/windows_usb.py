"""Discover attached Atlas CDC ports and STM32 ROM bootloaders on Windows."""
import ctypes
from ctypes import wintypes
from dataclasses import dataclass
import os
import re
from uuid import UUID

from firmware import PRODUCTS


@dataclass(frozen=True)
class UsbBoard:
    serial: str
    location: str
    port: str = ""
    role: str | None = None  # ROM DFU has no application role or COM port.

    @property
    def label(self):
        if self.role:
            return f"{product_name(self.role)}  |  {self.port}  |  {self.serial}"
        return f"STM32 bootloader (DFU)  |  {self.serial}"


def product_name(role):
    return PRODUCTS[role].rstrip(b"\0").decode("ascii")


class _PropertyKey(ctypes.Structure):
    _fields_ = [("guid", ctypes.c_ubyte * 16), ("pid", wintypes.DWORD)]

    def __init__(self, guid, pid):
        super().__init__((ctypes.c_ubyte * 16).from_buffer_copy(UUID(guid).bytes_le), pid)


# devpkey.h. Read these on the physical USB device, including for composite CDC.
_PRODUCT = _PropertyKey("540b947e-8b40-45bc-a8a2-6a0b894cbda2", 4)
_LOCATION = _PropertyKey("a45c254e-df1c-4efd-8020-67d146a850e0", 37)
_PARENT = _PropertyKey("4340a6c5-93fa-4706-972c-7b648008a5a7", 8)
_USB_ID = re.compile(r"USB\\VID_0483&PID_(5740|DF11)(&MI_[0-9A-F]{2})?\\([^\\]+)", re.I)
_BUFFER_SMALL = 0x1A


def _usb_ids(api):
    flags = 0x101  # CM_GETIDLIST_FILTER_ENUMERATOR | CM_GETIDLIST_FILTER_PRESENT
    size = wintypes.ULONG()
    for _ in range(4):
        status = api.CM_Get_Device_ID_List_SizeW(ctypes.byref(size), "USB", flags)
        if status == 0:
            ids = ctypes.create_unicode_buffer(size.value)
            status = api.CM_Get_Device_ID_ListW("USB", ids, size, flags)
            if status == 0:
                return ids[:].split("\0")
        if status != _BUFFER_SMALL:  # A plug event can grow the list between calls.
            raise OSError(f"Windows USB enumeration failed (Configuration Manager {status:#x}).")
    raise OSError("The USB device list changed during enumeration. Refresh the board list.")


def _property(api, instance, key):
    node, kind, size = wintypes.DWORD(), wintypes.DWORD(), wintypes.ULONG()
    if api.CM_Locate_DevNodeW(ctypes.byref(node), instance, 0) != 0:
        return ""
    args = (node, ctypes.byref(key), ctypes.byref(kind))
    if api.CM_Get_DevNode_PropertyW(*args, None, ctypes.byref(size), 0) != _BUFFER_SMALL:
        return ""
    data = ctypes.create_string_buffer(size.value)
    if api.CM_Get_DevNode_PropertyW(*args, data, ctypes.byref(size), 0) != 0:
        return ""
    # LocationPaths is a MULTI_SZ. Its first path identifies the physical socket.
    return data.raw.decode("utf-16-le", errors="replace").split("\0", 1)[0]


def _com_port(instance):
    import winreg
    key = rf"SYSTEM\CurrentControlSet\Enum\{instance}\Device Parameters"
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key) as opened:
            name = winreg.QueryValueEx(opened, "PortName")[0]
            return name.upper() if re.fullmatch(r"COM[0-9]+", name, re.I) else ""
    except FileNotFoundError:
        return ""


def connected_boards():
    if os.name != "nt":
        raise OSError("USB-C uploads require Windows.")
    api = ctypes.windll.cfgmgr32
    boards = []
    for instance in _usb_ids(api):
        match = _USB_ID.fullmatch(instance)
        if not match:
            continue
        pid, interface, serial = match.groups()
        physical = instance
        if interface:
            physical = _property(api, instance, _PARENT)
            parent = _USB_ID.fullmatch(physical)
            if not parent or parent[1].upper() != pid.upper() or parent[2]:
                continue
            serial = parent[3]
        if not re.fullmatch("[A-Za-z0-9]+", serial):
            continue  # Windows synthesizes instance IDs for devices without a serial.
        location = _property(api, physical, _LOCATION).upper()
        if pid.upper() == "DF11":
            if not interface:
                boards.append(UsbBoard(serial.upper(), location))
            continue
        product = _property(api, physical, _PRODUCT)
        role = next((r for r in PRODUCTS if product_name(r) == product), None)
        port = _com_port(instance) if role else ""
        if port:
            boards.append(UsbBoard(serial.upper(), location, port, role))
    return sorted(boards, key=lambda board: (board.label, board.location))
