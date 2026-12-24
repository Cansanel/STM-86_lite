#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STM-86 LITE host tool (serial console / virtual keyboard / touchpad)

Host-side companion for the 8086 PC emulator running on the STM-86 LITE board
(STM32F429 + ILI9341 240x320 + FMC 8080 bus). Everything is done in one
window:

  * Serial connect / disconnect (115200 8N1, binary frame protocol A5 5A ...)
  * Touchpad mouse
        - Absolute positioning: pointer position on the pad = position on the
          DOS screen (hovering moves the pointer)
        - Relative movement: slide the mouse like a laptop touchpad, with
          adjustable sensitivity
        - Left/middle/right buttons, click-and-drag; wheel is sent over the
          protocol (effective when firmware/driver supports it)
  * Virtual keyboard
        - Full main key block + F1..F12 + arrows / Ins Home PgUp Del End PgDn
        - Click Shift / Ctrl / Alt to lock them; state is synced to DOS in real
          time (BDA 0x417)
        - Send a whole string with one click (trailing Enter optional)
        - Can capture the physical keyboard (Esc is also sent to DOS)
  * Screen scaling (FIT / 1:1 / 1:2 / 1:4 / FILL), viewport panning, MIPS
    overlay toggle
  * Disk swap / write protect / boot drive, pause / reset / save and load
    state / beep
  * Live run status and LITE_STATUS display, log window

Usage
    python stm86_host.py                # graphical interface
    python stm86_host.py --port COM3    # connect automatically on startup
    python stm86_host.py --selftest     # protocol self-test, no hardware/Tk/pyserial needed

Frame format (firmware/src/proto/proto.h)
    A5 5A | VER | TYPE | SEQ | LEN_L | LEN_H | PAYLOAD | CRC_L | CRC_H
    CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF) covers VER..PAYLOAD,
    payload is at most 1024 bytes.

Note: the mods field in a KEY frame only takes effect on modifier scancodes
(2A/36/1D/38); the firmware uses it to update the BDA keyboard flags. The mods
byte of ordinary keys is ignored. Therefore the host immediately sends a
modifier sync frame whenever the Shift / Ctrl / Alt state changes.
"""

import argparse
import queue
import struct
import sys
import threading
import time

# tkinter is only needed for the graphical interface; --selftest must run on
# machines without Tk as well.
try:
    import tkinter as tk
    from tkinter import messagebox, ttk
    from tkinter.scrolledtext import ScrolledText
    TK_OK = True
except Exception:  # pragma: no cover - headless python without Tk
    tk = None
    messagebox = None
    ttk = None
    ScrolledText = None
    TK_OK = False


# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------
SOF1 = 0xA5
SOF2 = 0x5A
PROTO_VER = 0x01
MAX_PAYLOAD = 1024
HEADER_LEN = 7          # SOF1 SOF2 VER TYPE SEQ LEN_L LEN_H
FRAME_OVERHEAD = 9      # header + CRC16

# Host -> device
T_HELLO = 0x01
T_PING = 0x02
T_SET_MODE = 0x10
T_GET_STATUS = 0x11
T_KEY = 0x20
T_MOUSE_REL = 0x21
T_MOUSE_ABS = 0x22
T_TEXT = 0x23
T_KEY_RELEASE = 0x24
T_DISK = 0x25
T_DOS_VER = 0x26
T_SAVE_STATE = 0x27
T_LOAD_STATE = 0x28
T_VIDEO = 0x2A
T_VIEW = 0x2B
T_BEEP = 0x2C
T_PAUSE = 0x2D
T_RESET = 0x55

# Device -> host
T_TERM_DATA = 0x30
T_COM_TX = 0x40
T_ACK = 0x80
T_NACK = 0x81
T_PONG = 0x82
T_HELLO_ACK = 0x83
T_STATUS = 0x91
T_LITE_STATUS = 0x92
T_LOG = 0xFF

# Protocol modes
MODE_NAMES = {0: "Terminal", 1: "Keyboard", 2: "Serial", 3: "ISP"}
MODE_TERM = 0
MODE_HID = 1

# VIEW subcommands
VIEW_SCALE = 0
VIEW_PAN = 1
VIEW_ABS = 2
VIEW_HOME = 3
VIEW_CYCLE = 4
VIEW_OVERLAY = 5

# DISK subcommands
DISK_BOOT_ORDER = 0
DISK_WRITE_PROTECT = 1
DISK_SWAP = 2
DISK_CYCLE = 3

# Display adapters (matches the firmware enum)
ADAPTER_LIST = ["Auto", "MDA", "HGC", "CGA", "EGA", "VGA", "MCGA"]
ADAPTER_NAMES = {0: "Auto", 1: "MDA", 2: "HGC", 3: "CGA", 4: "EGA",
                 5: "VGA", 6: "MCGA"}

# Scaling presets
SCALE_NAMES = {0: "Fit", 1: "1:1", 2: "1:2", 3: "1:4", 4: "Fill"}

# Common video modes
VIDEO_MODES = [
    ("Text 80x25 (3)", 0x03),
    ("CGA 320x200 (4)", 0x04),
    ("CGA 640x200 (6)", 0x06),
    ("EGA 320x200 (Dh)", 0x0D),
    ("VGA 320x200 256 (13h)", 0x13),
]

# Guest screen size
SRC_W = 640
SRC_H = 400

# Touchpad default pixel size
PAD_W = 600
PAD_H = 300


# ---------------------------------------------------------------------------
# Theme
# ---------------------------------------------------------------------------
COL_BG = "#0c1015"
COL_PANEL = "#141a22"
COL_PANEL2 = "#1b232d"
COL_EDGE = "#27313e"
COL_TEXT = "#dbe4ee"
COL_MUTED = "#7f8ea1"
COL_ACCENT = "#3a9bf0"
COL_ACCENT_HI = "#5cb4ff"
COL_ACCENT_FG = "#07131f"
COL_OK = "#3cc46e"
COL_WARN = "#e0a63a"
COL_ERR = "#e0575d"
COL_PAD = "#080c11"
COL_PAD_GRID = "#151d27"
COL_CROSS = "#2c6f9e"
COL_CURSOR = "#ffcc4d"
COL_KEY = "#222c38"
COL_KEY_HOVER = "#31404f"
COL_LOCK = "#d29a3a"
COL_LOCK_FG = "#151007"

FONT_UI = ("Microsoft YaHei UI", 9)
FONT_UI_B = ("Microsoft YaHei UI", 9, "bold")
FONT_SMALL = ("Microsoft YaHei UI", 8)
FONT_TITLE = ("Microsoft YaHei UI", 13, "bold")
FONT_PANEL = ("Microsoft YaHei UI", 8, "bold")
FONT_MONO = ("Consolas", 9)
FONT_KEY = ("Segoe UI", 9)


# ---------------------------------------------------------------------------
# CRC16-CCITT-FALSE
# ---------------------------------------------------------------------------
def crc16_ccitt(data, crc=0xFFFF):
    """MSB-first CRC16-CCITT-FALSE over *data*."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFFFF


# ---------------------------------------------------------------------------
# Frame building / parsing
# ---------------------------------------------------------------------------
class Frame(object):
    """One decoded protocol frame."""

    __slots__ = ("type", "seq", "payload")

    def __init__(self, ftype, seq, payload):
        self.type = ftype
        self.seq = seq
        self.payload = payload

    def __repr__(self):
        return "Frame(type=0x%02X, seq=%d, len=%d)" % (
            self.type, self.seq, len(self.payload))


def build_frame(ftype, seq, payload=b""):
    """Serialize a frame; raises ValueError if the payload is too large."""
    if isinstance(payload, str):
        payload = payload.encode("ascii", "replace")
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large (%d > %d)" % (len(payload), MAX_PAYLOAD))
    body = bytearray()
    body.append(PROTO_VER)
    body.append(ftype & 0xFF)
    body.append(seq & 0xFF)
    body.append(len(payload) & 0xFF)
    body.append((len(payload) >> 8) & 0xFF)
    body.extend(payload)
    crc = crc16_ccitt(bytes(body))
    out = bytearray((SOF1, SOF2))
    out.extend(body)
    out.append(crc & 0xFF)
    out.append((crc >> 8) & 0xFF)
    return bytes(out)


class FrameParser(object):
    """Incremental frame parser that tolerates noise and bad CRCs."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.resync_bytes = 0

    def reset(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.resync_bytes = 0

    def feed(self, data):
        """Append *data* and return the list of complete parsed frames."""
        if data:
            self.buf.extend(data)
        frames = []
        while True:
            frame = self._extract()
            if frame is None:
                break
            frames.append(frame)
        return frames

    def _drop_sync(self):
        """Skip ahead to the next likely A5 5A position."""
        buf = self.buf
        idx = -1
        for i in range(1, len(buf) - 1):
            if buf[i] == SOF1 and buf[i + 1] == SOF2:
                idx = i
                break
        if idx > 0:
            self.resync_bytes += idx
            del buf[:idx]
        else:
            keep = 1 if buf and buf[-1] == SOF1 else 0
            self.resync_bytes += len(buf) - keep
            del buf[:len(buf) - keep]

    def _extract(self):
        buf = self.buf
        while len(buf) >= 2:
            if buf[0] != SOF1 or buf[1] != SOF2:
                self._drop_sync()
                continue
            if len(buf) < HEADER_LEN:
                return None
            if buf[2] != PROTO_VER:
                self.resync_bytes += 1
                del buf[:1]
                continue
            length = buf[5] | (buf[6] << 8)
            if length > MAX_PAYLOAD:
                self.resync_bytes += 1
                del buf[:1]
                continue
            total = HEADER_LEN + length + 2
            if len(buf) < total:
                return None
            body = bytes(buf[2:HEADER_LEN + length])
            crc_rx = buf[HEADER_LEN + length] | (buf[HEADER_LEN + length + 1] << 8)
            if crc16_ccitt(body) != crc_rx:
                self.crc_errors += 1
                self.resync_bytes += 1
                del buf[:1]
                continue
            ftype = buf[3]
            seq = buf[4]
            payload = bytes(buf[HEADER_LEN:HEADER_LEN + length])
            del buf[:total]
            return Frame(ftype, seq, payload)
        return None


# ---------------------------------------------------------------------------
# Payload builders (host -> board)
# ---------------------------------------------------------------------------
def pl_hello(name):
    return name.encode("ascii", "replace")[:64]


def pl_ping(cookie):
    return struct.pack("<I", cookie & 0xFFFFFFFF)


def pl_set_mode(mode):
    return bytes((mode & 0xFF,))


def pl_key(action, scancode, ascii_code, mods):
    return bytes((action & 0xFF, scancode & 0xFF, ascii_code & 0xFF, mods & 0xFF))


def pl_mouse_rel(dx, dy, wheel, buttons):
    return struct.pack("<hhbB", int(dx), int(dy), int(wheel), buttons & 0xFF)


def pl_mouse_abs(x, y, buttons, wheel=0):
    return struct.pack("<HHBb", int(x) & 0xFFFF, int(y) & 0xFFFF,
                       buttons & 0xFF, int(wheel))


def pl_text(text):
    if isinstance(text, str):
        data = text.encode("latin-1", "replace")
    else:
        data = bytes(text)
    return data[:MAX_PAYLOAD]


def pl_view_scale(mode):
    return bytes((VIEW_SCALE, mode & 0xFF))


def pl_view_pan(dx, dy):
    return bytes((VIEW_PAN,)) + struct.pack("<hh", int(dx), int(dy))


def pl_view_abs(x, y):
    return bytes((VIEW_ABS,)) + struct.pack("<HH", int(x) & 0xFFFF, int(y) & 0xFFFF)


def pl_view_simple(sub):
    return bytes((sub & 0xFF,))


def pl_beep(freq_hz, duration_ms):
    return struct.pack("<HH", int(freq_hz) & 0xFFFF, int(duration_ms) & 0xFFFF)


def pl_video(adapter, mode=None):
    if mode is None:
        return bytes((adapter & 0xFF,))
    return bytes((adapter & 0xFF, mode & 0xFF))


def pl_disk_arg(sub, value):
    return bytes((sub & 0xFF, value & 0xFF))


def pl_disk_cycle(drive):
    return bytes((DISK_CYCLE, drive & 0xFF))


def pl_pause(on):
    return bytes((1 if on else 0,))


# ---------------------------------------------------------------------------
# Device payload decoding
# ---------------------------------------------------------------------------
class Status(object):
    """0x91 STATUS (54 bytes)."""

    def __init__(self, payload):
        if len(payload) < 54:
            raise ValueError("STATUS payload too short: %d" % len(payload))
        self.fw_version = struct.unpack_from("<I", payload, 0)[0]
        self.uptime_ms = struct.unpack_from("<I", payload, 4)[0]
        self.mips_x10 = struct.unpack_from("<I", payload, 8)[0]
        (self.cs, self.ip) = struct.unpack_from("<HH", payload, 12)
        (self.ax, self.bx, self.cx, self.dx) = struct.unpack_from("<HHHH", payload, 16)
        self.video_mode = payload[24]
        self.video_graphics = payload[25]
        self.running = payload[26]
        self.paused = payload[27]
        (self.mouse_x, self.mouse_y) = struct.unpack_from("<HH", payload, 28)
        self.mouse_buttons = payload[32]
        self.card_present = payload[33]
        self.card_blocks = struct.unpack_from("<I", payload, 34)[0]
        self.battery_mv = struct.unpack_from("<I", payload, 38)[0]
        self.proto_mode = payload[42]
        self.console_bytes = payload[43]
        self.rx_overflow = payload[44]
        self.mips_x100 = struct.unpack_from("<I", payload, 45)[0]
        self.sound_activity = payload[49]
        self.status_hz = payload[50]

        # STATUS v2 (64 bytes): boot-time speed-training results.
        self.sd_bus = 0
        self.sd_wide = 0
        self.sd_spi_delay = 0
        self.sd_clk_khz = 0
        self.sd_read_kbps = 0
        self.sram_read_mbs = 0
        self.sram_write_mbs = 0
        if len(payload) >= 64:
            self.sd_bus = payload[54]
            if self.sd_bus == 1:
                self.sd_wide = payload[55]
            else:
                self.sd_spi_delay = payload[55]
            self.sd_clk_khz = struct.unpack_from("<H", payload, 56)[0]
            self.sd_read_kbps = struct.unpack_from("<H", payload, 58)[0]
            self.sram_read_mbs = struct.unpack_from("<H", payload, 60)[0]
            self.sram_write_mbs = struct.unpack_from("<H", payload, 62)[0]


class LiteStatus(object):
    """0x92 LITE_STATUS (24 bytes)."""

    def __init__(self, payload):
        if len(payload) < 24:
            raise ValueError("LITE_STATUS payload too short: %d" % len(payload))
        self.scale_mode = payload[0]
        self.div = payload[1]
        (self.view_x, self.view_y) = struct.unpack_from("<HH", payload, 2)
        (self.src_w, self.src_h) = struct.unpack_from("<HH", payload, 6)
        self.adapter = payload[10]
        self.lcd_ok = payload[11]
        self.sram_ok = payload[12]
        self.sd_ok = payload[13]
        self.insn_count = struct.unpack_from("<I", payload, 14)[0]
        self.frames = struct.unpack_from("<I", payload, 18)[0]
        self.fps_x10 = struct.unpack_from("<H", payload, 22)[0]


class HelloAck(object):
    """0x83 HELLO_ACK (at least 12 bytes)."""

    def __init__(self, payload):
        if len(payload) < 12:
            raise ValueError("HELLO_ACK payload too short: %d" % len(payload))
        self.fw_version = struct.unpack_from("<I", payload, 0)[0]
        self.features = struct.unpack_from("<I", payload, 4)[0]
        self.max_payload = struct.unpack_from("<H", payload, 8)[0]
        self.mode = payload[10]
        self.proto_ver = payload[11]


# ---------------------------------------------------------------------------
# Serial link (pyserial is imported lazily; --selftest does not need it)
# ---------------------------------------------------------------------------
class LinkError(Exception):
    pass


class SerialLink(object):
    """Owns the serial port, frame writes and the background reader thread."""

    def __init__(self, events):
        self.events = events            # (kind, data) queue for the GUI
        self.lock = threading.Lock()    # guards self.ser and all writes
        self.ser = None
        self.seq = 0
        self.reader = None
        self.stop_flag = threading.Event()
        self.parser = FrameParser()
        self.port_name = ""
        self._crc_errors_reported = 0

    @staticmethod
    def available_ports():
        try:
            from serial.tools import list_ports
        except Exception:
            return []
        try:
            return sorted(p.device for p in list_ports.comports())
        except Exception:
            return []

    def is_open(self):
        return self.ser is not None

    def open(self, port, baud=115200):
        try:
            import serial
        except ImportError:
            raise LinkError(
                "pyserial is not installed; run: python -m pip install pyserial")
        self.close()
        try:
            ser = serial.Serial(port, baudrate=baud, bytesize=serial.EIGHTBITS,
                                parity=serial.PARITY_NONE,
                                stopbits=serial.STOPBITS_ONE,
                                timeout=0.2, write_timeout=3.0)
        except Exception as exc:
            raise LinkError("Cannot open %s: %s" % (port, exc))
        with self.lock:
            self.ser = ser
        # The board's CH340 auto-ISP circuit connects DTR/RTS to RST/BOOT0 via
        # two transistors. pyserial raises these signals when opening the port,
        # which makes the next reset enter the STM32 system bootloader (blank
        # screen, no firmware). Keep them deasserted for the whole session.
        try:
            ser.dtr = False
            ser.rts = False
        except Exception:
            pass
        self.port_name = port
        self.seq = 0
        self.parser = FrameParser()
        self._crc_errors_reported = 0
        self.stop_flag.clear()
        self.reader = threading.Thread(target=self._reader_loop,
                                       name="stm86-reader", daemon=True)
        self.reader.start()

    def close(self):
        self.stop_flag.set()
        with self.lock:
            ser = self.ser
            self.ser = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        self.reader = None

    def next_seq(self):
        self.seq = (self.seq % 255) + 1
        return self.seq

    def send(self, ftype, payload=b""):
        seq = self.next_seq()
        self._write(build_frame(ftype, seq, payload))
        return seq

    def send_raw(self, data):
        self._write(data)

    def _write(self, data):
        with self.lock:
            ser = self.ser
            if ser is None:
                raise LinkError("Serial port is not open")
            try:
                ser.write(data)
            except Exception as exc:
                raise LinkError("Serial write failed: %s" % exc)

    def _reader_loop(self):
        while not self.stop_flag.is_set():
            with self.lock:
                ser = self.ser
            if ser is None:
                break
            try:
                pending = ser.in_waiting
                data = ser.read(pending if pending else 1)
            except Exception as exc:
                if not self.stop_flag.is_set():
                    self.events.put(("error", "Serial read failed: %s" % exc))
                break
            if not data:
                continue
            for frame in self.parser.feed(data):
                self.events.put(("frame", frame))
            if self.parser.crc_errors != self._crc_errors_reported:
                self._crc_errors_reported = self.parser.crc_errors
                self.events.put(("crc_error", self._crc_errors_reported))


# ---------------------------------------------------------------------------
# PC scancode table (set 1 make codes) and physical keyboard translation
# ---------------------------------------------------------------------------
# A break frame only carries the make code; the firmware adds 0x80 itself, see
# handle_key() in proto.c.
KEYMAP = {
    "Escape": (0x01, 27), "BackSpace": (0x0E, 8), "Tab": (0x0F, 9),
    "Return": (0x1C, 13), "KP_Enter": (0x1C, 13), "space": (0x39, 32),
    "minus": (0x0C, ord("-")), "equal": (0x0D, ord("=")),
    "bracketleft": (0x1A, ord("[")), "bracketright": (0x1B, ord("]")),
    "semicolon": (0x27, ord(";")), "apostrophe": (0x28, ord("'")),
    "grave": (0x29, ord("`")), "backslash": (0x2B, ord("\\")),
    "comma": (0x33, ord(",")), "period": (0x34, ord(".")),
    "slash": (0x35, ord("/")),
    "Control_L": (0x1D, 0), "Control_R": (0x1D, 0),
    "Shift_L": (0x2A, 0), "Shift_R": (0x36, 0),
    "Alt_L": (0x38, 0), "Alt_R": (0x38, 0),
    "Caps_Lock": (0x3A, 0), "Num_Lock": (0x45, 0), "Scroll_Lock": (0x46, 0),
    "Up": (0x48, 0), "Down": (0x50, 0), "Left": (0x4B, 0), "Right": (0x4D, 0),
    "Home": (0x47, 0), "End": (0x4F, 0), "Prior": (0x49, 0),
    "Next": (0x51, 0), "Insert": (0x52, 0), "Delete": (0x53, 0),
    "KP_Multiply": (0x37, ord("*")), "KP_Add": (0x4E, ord("+")),
    "KP_Subtract": (0x4A, ord("-")), "KP_Decimal": (0x53, ord(".")),
    "KP_0": (0x52, ord("0")), "KP_1": (0x4F, ord("1")),
    "KP_2": (0x50, ord("2")), "KP_3": (0x51, ord("3")),
    "KP_4": (0x4B, ord("4")), "KP_5": (0x4C, ord("5")),
    "KP_6": (0x4D, ord("6")), "KP_7": (0x47, ord("7")),
    "KP_8": (0x48, ord("8")), "KP_9": (0x49, ord("9")),
}

for _i, _ch in enumerate("1234567890"):
    KEYMAP[_ch] = (0x02 + _i, ord(_ch))
for _i, _ch in enumerate("qwertyuiop"):
    KEYMAP[_ch] = (0x10 + _i, ord(_ch))
for _i, _ch in enumerate("asdfghjkl"):
    KEYMAP[_ch] = (0x1E + _i, ord(_ch))
for _i, _ch in enumerate("zxcvbnm"):
    KEYMAP[_ch] = (0x2C + _i, ord(_ch))
for _i in range(1, 13):
    KEYMAP["F%d" % _i] = (0x3B + _i - 1 if _i <= 10 else 0x57 + _i - 11, 0)
del _i, _ch

SHIFT_KEYS = ("Shift_L", "Shift_R")
CTRL_KEYS = ("Control_L", "Control_R")
ALT_KEYS = ("Alt_L", "Alt_R")

# When virtual Shift is locked, unshifted characters from the physical keyboard
# must be mapped to their shifted counterparts.
_SHIFT_CHARS = {
    "1": "!", "2": "@", "3": "#", "4": "$", "5": "%", "6": "^",
    "7": "&", "8": "*", "9": "(", "0": ")", "-": "_", "=": "+",
    "`": "~", "[": "{", "]": "}", "\\": "|", ";": ":", "'": '"',
    ",": "<", ".": ">", "/": "?",
}


def normalize_keysym(keysym):
    """Normalize a tkinter keysym into the KEYMAP key space."""
    if len(keysym) == 1:
        return keysym.lower()
    return keysym


def translate_key(keysym, char, shift, ctrl, alt):
    """Return (scancode, ASCII, mods), or None if the key is not in the table."""
    entry = KEYMAP.get(normalize_keysym(keysym))
    if entry is None:
        return None
    scancode, fallback_ascii = entry
    ascii_code = fallback_ascii
    if char and len(char) == 1:
        code = ord(char)
        if 32 <= code <= 126:
            ascii_code = code
        elif code in (13, 8, 9, 27):
            ascii_code = code
    mods = (0x01 if shift else 0) | (0x02 if ctrl else 0) | (0x04 if alt else 0)
    return scancode, ascii_code, mods


# ---------------------------------------------------------------------------
# Virtual keyboard layout
# ---------------------------------------------------------------------------
def _vk_spec(label, scan, base=0, shifted=None, span=1, kind="key"):
    if shifted is None:
        shifted = base
    return {"label": label, "scan": scan, "base": base, "shifted": shifted,
            "span": span, "kind": kind}


# Each row runs left to right; the main key block has a fixed 16 columns (see
# _build_vk_keys).
_VK_ROWS = [
    [
        _vk_spec("Esc", 0x01, 27),
        _vk_spec("F1", 0x3B), _vk_spec("F2", 0x3C), _vk_spec("F3", 0x3D),
        _vk_spec("F4", 0x3E), _vk_spec("F5", 0x3F), _vk_spec("F6", 0x40),
        _vk_spec("F7", 0x41), _vk_spec("F8", 0x42), _vk_spec("F9", 0x43),
        _vk_spec("F10", 0x44), _vk_spec("F11", 0x57), _vk_spec("F12", 0x58),
    ],
    [
        _vk_spec("`", 0x29, 0x60, 0x7E),
        _vk_spec("1", 0x02, 0x31, 0x21), _vk_spec("2", 0x03, 0x32, 0x40),
        _vk_spec("3", 0x04, 0x33, 0x23), _vk_spec("4", 0x05, 0x34, 0x24),
        _vk_spec("5", 0x06, 0x35, 0x25), _vk_spec("6", 0x07, 0x36, 0x5E),
        _vk_spec("7", 0x08, 0x37, 0x26), _vk_spec("8", 0x09, 0x38, 0x2A),
        _vk_spec("9", 0x0A, 0x39, 0x28), _vk_spec("0", 0x0B, 0x30, 0x29),
        _vk_spec("-", 0x0C, 0x2D, 0x5F), _vk_spec("=", 0x0D, 0x3D, 0x2B),
        _vk_spec("Backspace", 0x0E, 8, span=3),
    ],
    [
        _vk_spec("Tab", 0x0F, 9, span=2),
        _vk_spec("Q", 0x10, 0x71, 0x51), _vk_spec("W", 0x11, 0x77, 0x57),
        _vk_spec("E", 0x12, 0x65, 0x45), _vk_spec("R", 0x13, 0x72, 0x52),
        _vk_spec("T", 0x14, 0x74, 0x54), _vk_spec("Y", 0x15, 0x79, 0x59),
        _vk_spec("U", 0x16, 0x75, 0x55), _vk_spec("I", 0x17, 0x69, 0x49),
        _vk_spec("O", 0x18, 0x6F, 0x4F), _vk_spec("P", 0x19, 0x70, 0x50),
        _vk_spec("[", 0x1A, 0x5B, 0x7B), _vk_spec("]", 0x1B, 0x5D, 0x7D),
        _vk_spec("\\", 0x2B, 0x5C, 0x7C, span=2),
    ],
    [
        _vk_spec("Caps", 0x3A, span=2, kind="caps"),
        _vk_spec("A", 0x1E, 0x61, 0x41), _vk_spec("S", 0x1F, 0x73, 0x53),
        _vk_spec("D", 0x20, 0x64, 0x44), _vk_spec("F", 0x21, 0x66, 0x46),
        _vk_spec("G", 0x22, 0x67, 0x47), _vk_spec("H", 0x23, 0x68, 0x48),
        _vk_spec("J", 0x24, 0x6A, 0x4A), _vk_spec("K", 0x25, 0x6B, 0x4B),
        _vk_spec("L", 0x26, 0x6C, 0x4C),
        _vk_spec(";", 0x27, 0x3B, 0x3A), _vk_spec("'", 0x28, 0x27, 0x22),
        _vk_spec("Enter", 0x1C, 13, span=3),
    ],
    [
        _vk_spec("Shift", 0x2A, span=3, kind="shift"),
        _vk_spec("Z", 0x2C, 0x7A, 0x5A), _vk_spec("X", 0x2D, 0x78, 0x58),
        _vk_spec("C", 0x2E, 0x63, 0x43), _vk_spec("V", 0x2F, 0x76, 0x56),
        _vk_spec("B", 0x30, 0x62, 0x42), _vk_spec("N", 0x31, 0x6E, 0x4E),
        _vk_spec("M", 0x32, 0x6D, 0x4D),
        _vk_spec(",", 0x33, 0x2C, 0x3C), _vk_spec(".", 0x34, 0x2E, 0x3E),
        _vk_spec("/", 0x35, 0x2F, 0x3F),
        _vk_spec("Shift", 0x36, span=3, kind="shift"),
    ],
    [
        _vk_spec("Ctrl", 0x1D, span=2, kind="ctrl"),
        _vk_spec("Alt", 0x38, span=2, kind="alt"),
        _vk_spec("Space", 0x39, 32, span=8),
        _vk_spec("Alt", 0x38, span=2, kind="alt"),
        _vk_spec("Ctrl", 0x1D, span=2, kind="ctrl"),
    ],
]

_VK_NAV = [
    (1, 16, "Ins", 0x52), (1, 17, "Home", 0x47), (1, 18, "PgUp", 0x49),
    (2, 16, "Del", 0x53), (2, 17, "End", 0x4F), (2, 18, "PgDn", 0x51),
    (3, 17, "\u2191", 0x48),
    (4, 16, "\u2190", 0x4B), (4, 17, "\u2193", 0x50), (4, 18, "\u2192", 0x4D),
]


def _build_vk_keys():
    keys = []
    for row, specs in enumerate(_VK_ROWS):
        col = 0
        for spec in specs:
            item = dict(spec)
            item["row"] = row
            item["col"] = col
            keys.append(item)
            col += item["span"]
    for row, col, label, scan in _VK_NAV:
        keys.append(_vk_spec(label, scan))
        keys[-1]["row"] = row
        keys[-1]["col"] = col
    return keys


VK_KEYS = _build_vk_keys()


def _ctrl_ascii(code):
    """DOS ASCII convention for Ctrl key combinations."""
    if 0x61 <= code <= 0x7A:
        return code - 0x60
    if 0x40 <= code <= 0x5F:
        return code - 0x40
    if code == 0x20:
        return 0
    if code == 0x3F:
        return 0x7F
    return code


def _vk_ascii(key, shift, ctrl, caps=False):
    upper = shift
    if 0x61 <= key["base"] <= 0x7A:
        upper = shift != caps      # Caps Lock only affects letters
    code = key["shifted"] if upper else key["base"]
    if ctrl:
        code = _ctrl_ascii(code)
    return code & 0xFF


# ---------------------------------------------------------------------------
# Small helper functions
# ---------------------------------------------------------------------------
def fmt_uptime(ms):
    total = int(ms) // 1000
    return "%d:%02d:%02d" % (total // 3600, (total // 60) % 60, total % 60)


def fmt_mode(mode):
    return "%s (%d)" % (MODE_NAMES.get(mode, "?"), mode)


def fmt_video(mode):
    table = {
        0x00: "Text 40x25", 0x01: "Text 40x25",
        0x02: "Text 80x25", 0x03: "Text 80x25",
        0x04: "CGA 320x200 4 colors", 0x05: "CGA 320x200 mono",
        0x06: "CGA 640x200 mono", 0x0D: "EGA 320x200 16 colors",
        0x0E: "EGA 640x200 16 colors", 0x10: "EGA 640x350 16 colors",
        0x12: "VGA 640x480 16 colors", 0x13: "VGA 320x200 256 colors",
    }
    return "%02Xh %s" % (mode, table.get(mode, "unknown"))


def fmt_sound(activity):
    if not activity:
        return "idle"
    names = []
    for bit, name in ((0x01, "beep"), (0x02, "SB"), (0x04, "AdLib"),
                      (0x08, "Covox")):
        if activity & bit:
            names.append(name)
    return " + ".join(names) if names else "0x%02X" % activity


def _clamp(value, low, high):
    return low if value < low else (high if value > high else value)


# ---------------------------------------------------------------------------
# Reusable widgets (plain objects that hold Tk widgets internally; nothing
# touches Tk when imported headless)
# ---------------------------------------------------------------------------
class Panel(object):
    """Dark panel with a title bar."""

    def __init__(self, parent, title):
        self.frame = tk.Frame(parent, bg=COL_PANEL, bd=0,
                              highlightthickness=1,
                              highlightbackground=COL_EDGE)
        head = tk.Frame(self.frame, bg=COL_PANEL2)
        head.pack(side=tk.TOP, fill=tk.X)
        tk.Label(head, text=title, bg=COL_PANEL2, fg=COL_MUTED,
                 font=FONT_PANEL, anchor="w").pack(side=tk.LEFT,
                                                   padx=10, pady=5)
        self.head = head
        self.body = tk.Frame(self.frame, bg=COL_PANEL)
        self.body.pack(fill=tk.BOTH, expand=True, padx=10, pady=8)

    def pack(self, **kw):
        self.frame.pack(**kw)

    def grid(self, **kw):
        self.frame.grid(**kw)


class VKey(object):
    """Virtual keyboard key: highlights when pressed, supports a locked state."""

    def __init__(self, parent, text, font=None):
        self.frame = tk.Frame(parent, bg=COL_KEY, bd=0,
                              highlightthickness=1,
                              highlightbackground=COL_EDGE)
        self.label = tk.Label(self.frame, text=text, bg=COL_KEY, fg=COL_TEXT,
                              font=font or FONT_KEY, bd=0)
        self.label.pack(fill=tk.BOTH, expand=True, padx=1, pady=1)
        self.on_press = None
        self.on_release = None
        self.pressed = False
        self.hover = False
        self.locked = False
        for widget in (self.frame, self.label):
            widget.bind("<ButtonPress-1>", self._press)
            widget.bind("<ButtonRelease-1>", self._release)
            widget.bind("<Enter>", self._enter)
            widget.bind("<Leave>", self._leave)

    def grid(self, **kw):
        self.frame.grid(**kw)

    def set_locked(self, on):
        self.locked = bool(on)
        self._paint()

    def _press(self, _event=None):
        if self.pressed:
            return
        self.pressed = True
        self._paint()
        if self.on_press:
            self.on_press()

    def _release(self, _event=None):
        if not self.pressed:
            return
        self.pressed = False
        self._paint()
        if self.on_release:
            self.on_release()

    def _enter(self, _event=None):
        self.hover = True
        self._paint()

    def _leave(self, _event=None):
        self.hover = False
        if self.pressed:
            self._release()
        else:
            self._paint()

    def _paint(self):
        if self.pressed:
            bg, fg = COL_ACCENT, COL_ACCENT_FG
        elif self.locked:
            bg, fg = COL_LOCK, COL_LOCK_FG
        elif self.hover:
            bg, fg = COL_KEY_HOVER, COL_TEXT
        else:
            bg, fg = COL_KEY, COL_TEXT
        self.frame.config(bg=bg)
        self.label.config(bg=bg, fg=fg)


class Segmented(object):
    """Segmented selector (a row of mutually exclusive buttons)."""

    def __init__(self, parent, options, command):
        self.frame = tk.Frame(parent, bg=COL_PANEL)
        self.command = command
        self.buttons = {}
        self.value = None
        for text, value in options:
            btn = tk.Button(self.frame, text=text, bg=COL_PANEL2, fg=COL_MUTED,
                            activebackground=COL_KEY_HOVER,
                            activeforeground=COL_TEXT, relief=tk.FLAT, bd=0,
                            highlightthickness=0, padx=9, pady=4,
                            cursor="hand2", font=FONT_UI,
                            command=lambda v=value: self._click(v))
            btn.pack(side=tk.LEFT, padx=(0, 4))
            self.buttons[value] = btn
        if self.buttons:
            self.set(next(iter(self.buttons)))

    def _click(self, value):
        self.set(value)
        if self.command:
            self.command(value)

    def set(self, value):
        if value not in self.buttons:
            return
        self.value = value
        for val, btn in self.buttons.items():
            if val == value:
                btn.config(bg=COL_ACCENT, fg=COL_ACCENT_FG,
                           activebackground=COL_ACCENT_HI)
            else:
                btn.config(bg=COL_PANEL2, fg=COL_MUTED,
                           activebackground=COL_KEY_HOVER)

    def grid(self, **kw):
        self.frame.grid(**kw)

    def pack(self, **kw):
        self.frame.pack(**kw)


def make_button(parent, text, command, kind="normal", font=None,
                padx=10, pady=4, width=None):
    styles = {
        "normal": (COL_PANEL2, COL_TEXT, COL_KEY_HOVER),
        "primary": (COL_ACCENT, COL_ACCENT_FG, COL_ACCENT_HI),
        "warn": (COL_WARN, "#161006", "#f0bd5a"),
        "danger": ("#3a1d20", "#ff9a9e", "#4d262a"),
        "ghost": (COL_PANEL, COL_MUTED, COL_PANEL2),
    }
    bg, fg, hover = styles.get(kind, styles["normal"])
    btn = tk.Button(parent, text=text, command=command, bg=bg, fg=fg,
                    activebackground=hover, activeforeground=fg,
                    relief=tk.FLAT, bd=0, highlightthickness=0,
                    padx=padx, pady=pady, cursor="hand2",
                    font=font or FONT_UI)
    if width:
        btn.config(width=width)
    btn.bind("<Enter>", lambda _e: btn.config(bg=hover))
    btn.bind("<Leave>", lambda _e: btn.config(bg=bg))
    return btn


def make_check(parent, text, variable, command=None):
    return tk.Checkbutton(parent, text=text, variable=variable,
                          command=command, bg=COL_PANEL, fg=COL_TEXT,
                          activebackground=COL_PANEL, activeforeground=COL_TEXT,
                          selectcolor=COL_PANEL2, highlightthickness=0, bd=0,
                          anchor="w", cursor="hand2", font=FONT_UI)


def make_label(parent, text=None, fg=COL_TEXT, font=None, bg=COL_PANEL, **kw):
    opts = {"bg": bg, "fg": fg, "font": font or FONT_UI}
    if text is not None:
        opts["text"] = text
    opts.update(kw)
    return tk.Label(parent, **opts)


# ---------------------------------------------------------------------------
# GUI main application
# ---------------------------------------------------------------------------
class HostApp(object):
    """Single-window host application."""

    POLL_MS = 25
    STATUS_MS = 500

    def __init__(self, root, baud=115200):
        self.root = root
        self.baud = baud
        self.events = queue.Queue()
        self.link = SerialLink(self.events)
        self.connected = False
        self.status = None
        self.lite = None
        self.closing = False

        # Keyboard state: locked modifiers + physical key press counters
        self.lock_mods = {"shift": False, "ctrl": False, "alt": False}
        self.phys_mods = {"shift": 0, "ctrl": 0, "alt": 0}
        self.caps_lock = False
        self.caps_widgets = []
        self.down_keysyms = set()
        self.mod_widgets = {"shift": [], "ctrl": [], "alt": []}

        # Mouse state
        self.mouse_mask = 0
        self.guest_mouse = [SRC_W // 2, SRC_H // 2]
        self.pad_mode = tk.StringVar(value="abs")
        self.sens_var = tk.StringVar(value="2x")
        self.rel_last = None
        self.rel_acc = [0.0, 0.0]
        self.rel_job = None
        self.abs_pending = None
        self.abs_job = None
        self.mouse_send_ts = 0.0
        self.pad_cross_h = None
        self.pad_cross_v = None
        self.pad_cursor = None
        self.pad_configure_job = None

        # Panel state
        self.pan_step_var = tk.StringVar(value="32")
        self.overlay_var = tk.BooleanVar(value=False)
        self.capture_var = tk.BooleanVar(value=False)
        self.text_var = tk.StringVar(value="")
        self.enter_var = tk.BooleanVar(value=True)
        self.follow_var = tk.BooleanVar(value=True)
        self.port_var = tk.StringVar(value="")
        self.mode_var = tk.StringVar(value="Mode: -")
        self.mods_var = tk.StringVar(value="")
        self.pad_hint = tk.StringVar(value="")
        self.pad_coord_var = tk.StringVar(value="Pointer -")
        self.pad_btn_var = tk.StringVar(value="Buttons: none")
        self.paused = False
        self.last_status_req = 0.0
        self.lite_init_done = False
        self.view_xy = (0, 0)
        self.display_win = None
        self.train_logged = False

        root.title("STM-86 LITE Host")
        root.configure(bg=COL_BG)
        screen_w = root.winfo_screenwidth()
        screen_h = root.winfo_screenheight()
        win_w = min(1360, max(960, screen_w - 60))
        win_h = min(860, max(640, screen_h - 90))
        root.geometry("%dx%d" % (win_w, win_h))
        root.minsize(min(1180, win_w), min(760, win_h))
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        self._setup_style()
        self._build_topbar()
        self._build_keyboard()
        self._build_main()
        self._build_status_panel()
        self._reset_status_panel()

        self._on_pad_mode("abs")
        self._update_mods_chip()
        self.refresh_ports()
        self._set_led("off", "Disconnected")
        self._log("Host ready: pick a serial port and click \"Connect\".")

        root.bind("<KeyPress>", self._on_key_press)
        root.bind("<KeyRelease>", self._on_key_release)
        root.bind("<FocusOut>", self._on_focus_out)

        self.root.after(self.POLL_MS, self._poll_events)
        self.root.after(self.STATUS_MS, self._tick)

    # ------------------------------------------------------------------
    # Theme
    # ------------------------------------------------------------------
    def _setup_style(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("TCombobox", fieldbackground=COL_PANEL2,
                        background=COL_PANEL2, foreground=COL_TEXT,
                        arrowcolor=COL_TEXT, bordercolor=COL_EDGE,
                        lightcolor=COL_EDGE, darkcolor=COL_EDGE,
                        padding=3)
        style.map("TCombobox",
                  fieldbackground=[("readonly", COL_PANEL2)],
                  foreground=[("readonly", COL_TEXT)],
                  selectbackground=[("readonly", COL_PANEL2)],
                  selectforeground=[("readonly", COL_TEXT)])
        style.configure("TEntry", fieldbackground=COL_PANEL2,
                        foreground=COL_TEXT, insertcolor=COL_TEXT,
                        bordercolor=COL_EDGE, lightcolor=COL_EDGE,
                        darkcolor=COL_EDGE, padding=3)
        self.root.option_add("*TCombobox*Listbox.background", COL_PANEL2)
        self.root.option_add("*TCombobox*Listbox.foreground", COL_TEXT)
        self.root.option_add("*TCombobox*Listbox.selectBackground", COL_ACCENT)
        self.root.option_add("*TCombobox*Listbox.selectForeground",
                             COL_ACCENT_FG)

    def _btn(self, parent, text, command, **kw):
        """In-app button: returns focus to the touchpad after running (so keyboard
        capture is not interrupted)."""
        def wrapped():
            command()
            if self.capture_var.get():
                try:
                    self.pad.focus_set()
                except Exception:
                    pass
        return make_button(parent, text, wrapped, **kw)

    def _check(self, parent, text, variable, command=None):
        def wrapped():
            if command:
                command()
            if self.capture_var.get():
                try:
                    self.pad.focus_set()
                except Exception:
                    pass
        return make_check(parent, text, variable, wrapped)

    # ------------------------------------------------------------------
    # Top bar
    # ------------------------------------------------------------------
    def _build_topbar(self):
        bar = tk.Frame(self.root, bg=COL_PANEL2)
        bar.pack(side=tk.TOP, fill=tk.X)
        inner = tk.Frame(bar, bg=COL_PANEL2)
        inner.pack(fill=tk.X, padx=14, pady=9)

        tk.Label(inner, text="STM-86 LITE", bg=COL_PANEL2, fg=COL_TEXT,
                 font=FONT_TITLE).pack(side=tk.LEFT)
        tk.Label(inner, text="  8086 PC Emulator - Host", bg=COL_PANEL2,
                 fg=COL_MUTED, font=FONT_UI).pack(side=tk.LEFT,
                                                  padx=(0, 16))
        tk.Frame(inner, bg=COL_EDGE, width=1, height=22).pack(side=tk.LEFT,
                                                              padx=(0, 14))

        make_label(inner, "Port", fg=COL_MUTED, bg=COL_PANEL2).pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(inner, textvariable=self.port_var,
                                       width=10, state="readonly",
                                       font=FONT_MONO)
        self.port_combo.pack(side=tk.LEFT, padx=(6, 4))
        self.refresh_btn = self._btn(inner, "Refresh", self.refresh_ports,
                                     padx=9)
        self.refresh_btn.pack(side=tk.LEFT, padx=(0, 4))
        self.connect_btn = self._btn(inner, "Connect", self.toggle_connect,
                                     kind="primary", padx=16)
        self.connect_btn.pack(side=tk.LEFT)

        tk.Label(inner, text="115200 8N1", bg=COL_PANEL2, fg=COL_MUTED,
                 font=FONT_SMALL).pack(side=tk.LEFT, padx=(8, 0))

        self.led_canvas = tk.Canvas(inner, width=14, height=14,
                                    bg=COL_PANEL2, highlightthickness=0)
        self.led_canvas.pack(side=tk.RIGHT, padx=(6, 0))
        self.led_item = self.led_canvas.create_oval(2, 2, 12, 12,
                                                    fill="#555f6c",
                                                    outline="#3a4450")
        self.led_var = tk.StringVar(value="Disconnected")
        tk.Label(inner, textvariable=self.led_var, bg=COL_PANEL2, fg=COL_MUTED,
                 font=FONT_UI).pack(side=tk.RIGHT, padx=(0, 2))
        tk.Label(inner, textvariable=self.mode_var, bg=COL_PANEL2,
                 fg=COL_MUTED, font=FONT_MONO).pack(side=tk.RIGHT,
                                                    padx=(0, 18))

        tk.Frame(bar, bg=COL_EDGE, height=1).pack(side=tk.BOTTOM, fill=tk.X)

    def _set_led(self, state, text):
        colors = {"off": "#555f6c", "wait": "#d9a23a", "warn": "#d9a23a",
                  "ok": COL_OK, "error": COL_ERR}
        self.led_canvas.itemconfigure(self.led_item,
                                      fill=colors.get(state, "#555f6c"))
        self.led_var.set(text)

    # ------------------------------------------------------------------
    # Main area
    # ------------------------------------------------------------------
    def _build_main(self):
        main = tk.Frame(self.root, bg=COL_BG)
        self.main_frame = main
        main.pack(fill=tk.BOTH, expand=True, padx=12, pady=8)
        main.columnconfigure(0, weight=0, minsize=336)
        main.columnconfigure(1, weight=1, minsize=430)
        main.columnconfigure(2, weight=0, minsize=372)
        main.rowconfigure(0, weight=1)

        left = tk.Frame(main, bg=COL_BG)
        left.grid(row=0, column=0, sticky="nsew")

        center = tk.Frame(main, bg=COL_BG)
        center.grid(row=0, column=1, sticky="nsew", padx=10)
        center.rowconfigure(0, weight=1)
        center.rowconfigure(1, weight=0, minsize=170)
        center.columnconfigure(0, weight=1)

        self._build_screen_panel(left)
        self._build_system_panel(left)
        self._build_pad_panel(center)
        self._build_log_panel(center)

    # -- Screen and viewport ---------------------------------------------
    def _build_screen_panel(self, parent):
        panel = Panel(parent, "Screen & Viewport")
        panel.pack(fill=tk.X)
        body = panel.body
        body.columnconfigure(0, weight=1)

        make_label(body, "Scale", fg=COL_MUTED, font=FONT_SMALL).grid(
            row=0, column=0, sticky="w")
        self.scale_seg = Segmented(
            body, [("Fit", 0), ("1:1", 1), ("1:2", 2), ("1:4", 3), ("Fill", 4)],
            self._on_scale)
        self.scale_seg.grid(row=1, column=0, sticky="w", pady=(3, 9))

        row = tk.Frame(body, bg=COL_PANEL)
        row.grid(row=2, column=0, sticky="ew")
        make_label(row, "Viewport step", fg=COL_MUTED,
                   font=FONT_SMALL).pack(side=tk.LEFT)
        step = ttk.Combobox(row, textvariable=self.pan_step_var, width=5,
                            state="readonly", values=("8", "16", "32", "64",
                                                      "128"),
                            font=FONT_MONO)
        step.pack(side=tk.LEFT, padx=(6, 6))
        make_label(row, "px", fg=COL_MUTED,
                   font=FONT_SMALL).pack(side=tk.LEFT)

        dpad = tk.Frame(body, bg=COL_PANEL)
        dpad.grid(row=3, column=0, sticky="ew", pady=(6, 0))
        for col in range(3):
            dpad.columnconfigure(col, weight=1, uniform="dpad")
        self._btn(dpad, "\u2191", lambda: self._pan(0, -1),
                  padx=8).grid(row=0, column=1, sticky="ew", padx=2, pady=2)
        self._btn(dpad, "\u2190", lambda: self._pan(-1, 0),
                  padx=8).grid(row=1, column=0, sticky="ew", padx=2, pady=2)
        self._btn(dpad, "Home", self._send_home,
                  padx=8).grid(row=1, column=1, sticky="ew", padx=2, pady=2)
        self._btn(dpad, "\u2192", lambda: self._pan(1, 0),
                  padx=8).grid(row=1, column=2, sticky="ew", padx=2, pady=2)
        self._btn(dpad, "\u2193", lambda: self._pan(0, 1),
                  padx=8).grid(row=2, column=1, sticky="ew", padx=2, pady=2)

        foot = tk.Frame(body, bg=COL_PANEL)
        foot.grid(row=4, column=0, sticky="ew", pady=(9, 0))
        self._check(foot, "MIPS overlay", self.overlay_var,
                    self._send_overlay).pack(side=tk.LEFT)
        self._btn(foot, "Cycle scale", self._send_cycle,
                  font=FONT_SMALL, padx=6, pady=2).pack(side=tk.RIGHT)
        self._btn(foot, "Display settings", self._open_display,
                  font=FONT_SMALL, padx=6, pady=2).pack(side=tk.RIGHT,
                                                        padx=(0, 4))

    def _on_scale(self, mode):
        self._send(T_VIEW, pl_view_scale(mode))

    def _pan(self, sign_x, sign_y):
        try:
            step = int(self.pan_step_var.get())
        except ValueError:
            step = 32
        self._send(T_VIEW, pl_view_pan(sign_x * step, sign_y * step))

    def _send_home(self):
        self.view_xy = (0, 0)
        self._send(T_VIEW, pl_view_simple(VIEW_HOME))

    def _send_cycle(self):
        self._send(T_VIEW, pl_view_simple(VIEW_CYCLE))

    def _send_overlay(self):
        self._send(T_VIEW, pl_view_simple(VIEW_OVERLAY))

    # -- Disk and system -------------------------------------------------
    def _build_system_panel(self, parent):
        panel = Panel(parent, "Disk & System")
        panel.pack(fill=tk.X, pady=(10, 0))
        body = panel.body
        body.columnconfigure(1, weight=1)
        body.columnconfigure(2, weight=1)

        make_label(body, "Boot", fg=COL_MUTED, font=FONT_SMALL,
                   width=6, anchor="w").grid(row=0, column=0, sticky="w")
        self._btn(body, "Boot from A:",
                  lambda: self._send_disk(DISK_BOOT_ORDER, 0),
                  font=FONT_SMALL, pady=3).grid(row=0, column=1, sticky="ew",
                                                padx=2, pady=2)
        self._btn(body, "Boot from C:",
                  lambda: self._send_disk(DISK_BOOT_ORDER, 1),
                  font=FONT_SMALL, pady=3).grid(row=0, column=2, sticky="ew",
                                                padx=2, pady=2)

        make_label(body, "Swap", fg=COL_MUTED, font=FONT_SMALL,
                   width=6, anchor="w").grid(row=1, column=0, sticky="w")
        self._btn(body, "A: next disk",
                  lambda: self._send_disk_cycle(1),
                  font=FONT_SMALL, pady=3).grid(row=1, column=1, sticky="ew",
                                                padx=2, pady=2)
        self._btn(body, "C: next disk",
                  lambda: self._send_disk_cycle(0),
                  font=FONT_SMALL, pady=3).grid(row=1, column=2, sticky="ew",
                                                padx=2, pady=2)

        self.wp_var = tk.BooleanVar(value=False)
        self._check(body, "Write protect", self.wp_var,
                    self._send_wp).grid(row=2, column=0, columnspan=3,
                                        sticky="w", pady=(4, 2))

        self.pause_btn = self._btn(body, "Pause", self._toggle_pause,
                                   kind="warn", font=FONT_SMALL, pady=3)
        self.pause_btn.grid(row=3, column=0, sticky="ew", padx=2, pady=2)
        self._btn(body, "Reset 8086", self._send_reset,
                  font=FONT_SMALL, pady=3).grid(row=3, column=1, sticky="ew",
                                                padx=2, pady=2)
        self._btn(body, "Beep", lambda: self._send(T_BEEP, pl_beep(880, 120)),
                  font=FONT_SMALL, pady=3).grid(row=3, column=2, sticky="ew",
                                                padx=2, pady=2)

        self._btn(body, "Save state",
                  lambda: self._send_action(T_SAVE_STATE, "Save state requested"),
                  font=FONT_SMALL, pady=3).grid(row=4, column=0, sticky="ew",
                                                padx=2, pady=2)
        self._btn(body, "Load state",
                  lambda: self._send_action(T_LOAD_STATE, "Load state requested"),
                  font=FONT_SMALL, pady=3).grid(row=4, column=1, sticky="ew",
                                                padx=2, pady=2)
        self._btn(body, "Ctrl+Alt+Del", self.send_ctrl_alt_del,
                  font=FONT_SMALL, pady=3, padx=4).grid(row=4, column=2,
                                                        sticky="ew",
                                                        padx=2, pady=2)

    def _send_disk(self, sub, value):
        self._send(T_DISK, pl_disk_arg(sub, value))
        self._log("Disk: %s=%d" % ("boot order" if sub == DISK_BOOT_ORDER
                                   else "argument", value),
                  "host")

    def _send_disk_cycle(self, drive):
        self._send(T_DISK, pl_disk_cycle(drive))
        self._log("Disk: %s next disk" % ("A:" if drive else "C:"), "host")

    def _send_wp(self):
        value = 1 if self.wp_var.get() else 0
        self._send(T_DISK, pl_disk_arg(DISK_WRITE_PROTECT, value))
        self._log("Disk: write protect %s" % ("on" if value else "off"), "host")

    def _send_action(self, ftype, text):
        if self._send(ftype, b""):
            self._log(text, "host")

    def _toggle_pause(self):
        self.paused = not self.paused
        if self._send(T_PAUSE, pl_pause(self.paused)):
            self._log("8086 %s" % ("paused" if self.paused else "resumed"), "host")
        self._apply_pause_ui()

    def _apply_pause_ui(self):
        self.pause_btn.config(text="Resume" if self.paused else "Pause")

    def _send_reset(self):
        self.paused = False
        self._apply_pause_ui()
        self.view_xy = (0, 0)
        self.lite_init_done = False
        self._set_caps(False)
        self._send(T_RESET, b"")
        self._log("8086 reset sent", "warn")

    def send_ctrl_alt_del(self):
        seq = [
            (1, 0x1D, 0x02),
            (1, 0x38, 0x06),
            (1, 0x53, 0x06),
            (0, 0x53, 0x06),
            (0, 0x38, 0x02),
            (0, 0x1D, 0x00),
        ]
        for index, (action, scan, mods) in enumerate(seq):
            self.root.after(index * 30,
                            lambda a=action, s=scan, m=mods:
                            self._send(T_KEY, pl_key(a, s, 0, m)))
        self.root.after(len(seq) * 30 + 20, self._sync_mods)
        self._log("Ctrl+Alt+Del sent", "host")

    # -- Display settings dialog -----------------------------------------
    def _open_display(self):
        if self.display_win is not None:
            try:
                self.display_win.deiconify()
                self.display_win.lift()
                return
            except Exception:
                self.display_win = None

        win = tk.Toplevel(self.root)
        self.display_win = win
        win.title("Display settings")
        win.configure(bg=COL_BG)
        win.transient(self.root)
        win.resizable(False, False)

        def close():
            self.display_win = None
            win.destroy()
        win.protocol("WM_DELETE_WINDOW", close)

        adapter_panel = Panel(win, "Display adapter")
        adapter_panel.pack(fill=tk.X, padx=12, pady=(12, 0))
        row = tk.Frame(adapter_panel.body, bg=COL_PANEL)
        row.pack(fill=tk.X)
        self.adapter_var = tk.IntVar(
            value=self.lite.adapter if self.lite is not None else 0)
        for index, name in enumerate(ADAPTER_LIST):
            tk.Radiobutton(
                row, text=name, value=index, variable=self.adapter_var,
                command=lambda: self._send(T_VIDEO,
                                           pl_video(self.adapter_var.get())),
                bg=COL_PANEL, fg=COL_TEXT, selectcolor=COL_PANEL2,
                activebackground=COL_PANEL, activeforeground=COL_TEXT,
                highlightthickness=0, bd=0, font=FONT_UI,
                cursor="hand2").pack(side=tk.LEFT, padx=(0, 8))

        mode_panel = Panel(win, "Video mode (for current adapter)")
        mode_panel.pack(fill=tk.X, padx=12, pady=(10, 0))
        modes = tk.Frame(mode_panel.body, bg=COL_PANEL)
        modes.pack(fill=tk.X)
        for index, (label, mode) in enumerate(VIDEO_MODES):
            self._btn(modes, label,
                      lambda m=mode: self._send(
                          T_VIDEO, pl_video(self.adapter_var.get(), m)),
                      font=FONT_SMALL, pady=3).grid(row=index // 3,
                                                    column=index % 3,
                                                    sticky="ew", padx=2,
                                                    pady=2)
        for col in range(3):
            modes.columnconfigure(col, weight=1)

        foot = tk.Frame(win, bg=COL_BG)
        foot.pack(fill=tk.X, padx=12, pady=12)
        self._btn(foot, "Close", close, kind="primary",
                  padx=18).pack(side=tk.RIGHT)

    # -- Touchpad --------------------------------------------------------
    def _build_pad_panel(self, parent):
        panel = Panel(parent, "Mouse Touchpad")
        panel.grid(row=0, column=0, sticky="nsew")
        body = panel.body

        head = tk.Frame(body, bg=COL_PANEL)
        head.pack(fill=tk.X)
        self.pad_seg = Segmented(head, [("Absolute", "abs"),
                                        ("Relative", "rel")],
                                 self._on_pad_mode)
        self.pad_seg.pack(side=tk.LEFT)
        make_label(head, textvariable=self.pad_hint, fg=COL_MUTED,
                   font=FONT_SMALL).pack(side=tk.LEFT, padx=(10, 0))

        make_label(head, "Sensitivity", fg=COL_MUTED,
                   font=FONT_SMALL).pack(side=tk.RIGHT, padx=(6, 0))
        self.sens_combo = ttk.Combobox(head, textvariable=self.sens_var,
                                       width=4, state="readonly",
                                       values=("1x", "1.5x", "2x", "3x", "4x"),
                                       font=FONT_MONO)
        self.sens_combo.pack(side=tk.RIGHT)

        self.pad = tk.Canvas(body, bg=COL_PAD, bd=0, highlightthickness=1,
                             highlightbackground=COL_EDGE, width=PAD_W,
                             height=260, cursor="crosshair", takefocus=True)
        self.pad.pack(fill=tk.BOTH, expand=True, pady=(8, 6))

        self.pad.bind("<Motion>", self._pad_motion)
        self.pad.bind("<B1-Motion>", self._pad_motion)
        self.pad.bind("<B2-Motion>", self._pad_motion)
        self.pad.bind("<B3-Motion>", self._pad_motion)
        self.pad.bind("<ButtonPress-1>", lambda e: self._pad_press(e, 1))
        self.pad.bind("<ButtonPress-2>", lambda e: self._pad_press(e, 2))
        self.pad.bind("<ButtonPress-3>", lambda e: self._pad_press(e, 3))
        self.pad.bind("<ButtonRelease-1>", lambda e: self._pad_release(e, 1))
        self.pad.bind("<ButtonRelease-2>", lambda e: self._pad_release(e, 2))
        self.pad.bind("<ButtonRelease-3>", lambda e: self._pad_release(e, 3))
        self.pad.bind("<MouseWheel>", self._pad_wheel)
        self.pad.bind("<Enter>", self._pad_enter)
        self.pad.bind("<Leave>", self._pad_leave)
        self.pad.bind("<Configure>", self._pad_configure)

        foot = tk.Frame(body, bg=COL_PANEL)
        foot.pack(fill=tk.X)
        make_label(foot, textvariable=self.pad_coord_var, fg=COL_TEXT,
                   font=FONT_MONO).pack(side=tk.LEFT)
        make_label(foot, textvariable=self.pad_btn_var, fg=COL_MUTED,
                   font=FONT_MONO).pack(side=tk.LEFT, padx=(14, 0))
        self._btn(foot, "Release buttons", self.release_mouse,
                  font=FONT_SMALL, padx=6, pady=2).pack(side=tk.RIGHT)
        self._btn(foot, "Center pointer", self.center_mouse,
                  font=FONT_SMALL, padx=6, pady=2).pack(side=tk.RIGHT,
                                                        padx=(0, 4))

    def _on_pad_mode(self, mode):
        self.rel_last = None
        self.rel_acc = [0.0, 0.0]
        if mode == "rel":
            self.pad_hint.set("Slide to move the pointer; hold left button to drag")
            self.sens_combo.config(state="readonly")
        else:
            self.pad_hint.set("Pad position = DOS screen position; hover to move")
            self.sens_combo.config(state="disabled")
        self._pad_rebuild()

    def _pad_size(self):
        width = self.pad.winfo_width()
        height = self.pad.winfo_height()
        if width <= 1 or height <= 1:
            width, height = PAD_W, PAD_H
        return width, height

    def _pad_to_guest(self, x, y):
        width, height = self._pad_size()
        gx = int(round(x * (SRC_W - 1) / float(max(1, width - 1))))
        gy = int(round(y * (SRC_H - 1) / float(max(1, height - 1))))
        return _clamp(gx, 0, SRC_W - 1), _clamp(gy, 0, SRC_H - 1)

    def _guest_to_pad(self, gx, gy):
        width, height = self._pad_size()
        px = gx * (width - 1) / float(max(1, SRC_W - 1))
        py = gy * (height - 1) / float(max(1, SRC_H - 1))
        return px, py

    def _pad_configure(self, _event=None):
        if self.pad_configure_job is not None:
            try:
                self.root.after_cancel(self.pad_configure_job)
            except Exception:
                pass
        self.pad_configure_job = self.root.after(60, self._pad_rebuild)

    def _pad_rebuild(self):
        self.pad_configure_job = None
        width, height = self._pad_size()
        canvas = self.pad
        canvas.delete("all")
        for gx in range(0, SRC_W + 1, 80):
            x = gx * (width - 1) / float(SRC_W)
            canvas.create_line(x, 0, x, height, fill=COL_PAD_GRID)
        for gy in range(0, SRC_H + 1, 80):
            y = gy * (height - 1) / float(SRC_H)
            canvas.create_line(0, y, width, y, fill=COL_PAD_GRID)
        canvas.create_rectangle(1, 1, width - 2, height - 2,
                                outline=COL_EDGE)
        canvas.create_text(10, height - 10, anchor="sw",
                           text=("Relative: slide to move the pointer, no button needed"
                                 if self.pad_mode.get() == "rel" else
                                 "Absolute: pointer position maps to the DOS screen"),
                           fill=COL_MUTED, font=FONT_SMALL)
        self.pad_cross_h = canvas.create_line(0, 0, 0, 0, fill=COL_CROSS,
                                              dash=(4, 6))
        self.pad_cross_v = canvas.create_line(0, 0, 0, 0, fill=COL_CROSS,
                                              dash=(4, 6))
        self.pad_cursor = canvas.create_oval(0, 0, 0, 0, outline=COL_CURSOR,
                                             width=2)
        self._move_cursor()

    def _move_cursor(self):
        if self.pad_cross_h is None:
            return
        width, height = self._pad_size()
        gx, gy = self.guest_mouse
        px, py = self._guest_to_pad(gx, gy)
        self.pad.coords(self.pad_cross_h, 0, py, width, py)
        self.pad.coords(self.pad_cross_v, px, 0, px, height)
        self.pad.coords(self.pad_cursor, px - 6, py - 6, px + 6, py + 6)

    def _pad_enter(self, event):
        self.rel_last = (event.x, event.y)

    def _pad_leave(self, _event=None):
        self.rel_last = None
        self._rel_flush()

    def _pad_motion(self, event):
        if self.pad_mode.get() == "abs":
            self._pad_abs(event)
        else:
            self._pad_rel(event)

    def _pad_abs(self, event):
        gx, gy = self._pad_to_guest(event.x, event.y)
        self.guest_mouse = [gx, gy]
        self._move_cursor()
        self._update_pad_footer()
        now = time.monotonic()
        if now - self.mouse_send_ts >= 0.012:
            self.mouse_send_ts = now
            self._send(T_MOUSE_ABS,
                       pl_mouse_abs(gx, gy, self.mouse_mask, 0))
        else:
            self.abs_pending = (gx, gy, self.mouse_mask)
            if self.abs_job is None:
                self.abs_job = self.root.after(12, self._abs_flush)

    def _abs_flush(self):
        self.abs_job = None
        if self.abs_pending is None:
            return
        gx, gy, mask = self.abs_pending
        self.abs_pending = None
        self.mouse_send_ts = time.monotonic()
        self._send(T_MOUSE_ABS, pl_mouse_abs(gx, gy, mask, 0))

    def _pad_abs_now(self, event):
        """Send button changes immediately so fast clicks are not merged and
        dropped by throttling."""
        gx, gy = self._pad_to_guest(event.x, event.y)
        self.guest_mouse = [gx, gy]
        self._move_cursor()
        self._update_pad_footer()
        if self.abs_job is not None:
            try:
                self.root.after_cancel(self.abs_job)
            except Exception:
                pass
            self.abs_job = None
        self.abs_pending = None
        self.mouse_send_ts = time.monotonic()
        self._send(T_MOUSE_ABS, pl_mouse_abs(gx, gy, self.mouse_mask, 0))

    def _pad_rel(self, event):
        if self.rel_last is None:
            self.rel_last = (event.x, event.y)
            return
        dx = event.x - self.rel_last[0]
        dy = event.y - self.rel_last[1]
        self.rel_last = (event.x, event.y)
        dx = _clamp(dx, -80, 80)
        dy = _clamp(dy, -80, 80)
        if not dx and not dy:
            return
        try:
            sens = float(self.sens_var.get().rstrip("x"))
        except ValueError:
            sens = 2.0
        self.rel_acc[0] += dx * sens
        self.rel_acc[1] += dy * sens
        if self.rel_job is None:
            now = time.monotonic()
            delay = 0 if (now - self.mouse_send_ts) >= 0.008 else 8
            if delay:
                self.rel_job = self.root.after(delay, self._rel_flush)
            else:
                self._rel_flush()

    def _rel_flush(self):
        self.rel_job = None
        dx = int(round(self.rel_acc[0]))
        dy = int(round(self.rel_acc[1]))
        self.rel_acc[0] -= dx
        self.rel_acc[1] -= dy
        if not dx and not dy:
            return
        self.mouse_send_ts = time.monotonic()
        self.guest_mouse[0] = _clamp(self.guest_mouse[0] + dx, 0, SRC_W - 1)
        self.guest_mouse[1] = _clamp(self.guest_mouse[1] + dy, 0, SRC_H - 1)
        self._move_cursor()
        self._update_pad_footer()
        self._send(T_MOUSE_REL, pl_mouse_rel(dx, dy, 0, self.mouse_mask))

    def _rel_button_change(self):
        if self.rel_job is not None:
            try:
                self.root.after_cancel(self.rel_job)
            except Exception:
                pass
            self.rel_job = None
        self._rel_flush()
        self.mouse_send_ts = time.monotonic()
        self._send(T_MOUSE_REL, pl_mouse_rel(0, 0, 0, self.mouse_mask))

    def _set_button(self, button, down):
        bit = {1: 0x01, 2: 0x02, 3: 0x04}.get(button)
        if not bit:
            return
        if down:
            self.mouse_mask |= bit
        else:
            self.mouse_mask &= 0xFF ^ bit
        self._update_pad_footer()

    def _update_pad_footer(self):
        mx, my = self.guest_mouse
        self.pad_coord_var.set("Pointer %d,%d" % (mx, my))
        names = []
        if self.mouse_mask & 0x01:
            names.append("L")
        if self.mouse_mask & 0x02:
            names.append("M")
        if self.mouse_mask & 0x04:
            names.append("R")
        self.pad_btn_var.set("Buttons: %s" %
                             ("+".join(names) if names else "none"))

    def _pad_press(self, event, button):
        self.pad.focus_set()
        self._set_button(button, True)
        if self.pad_mode.get() == "abs":
            self._pad_abs_now(event)
        else:
            self.rel_last = (event.x, event.y)
            self._rel_button_change()
        return "break"

    def _pad_release(self, event, button):
        self._set_button(button, False)
        if self.pad_mode.get() == "abs":
            self._pad_abs_now(event)
        else:
            self.rel_last = (event.x, event.y)
            self._rel_button_change()
        return "break"

    def _pad_wheel(self, event):
        delta = event.delta
        if abs(delta) >= 120:
            step = int(delta / 120)
        else:
            step = 1 if delta > 0 else -1
        step = _clamp(step, -3, 3) or 1
        self._send(T_MOUSE_REL, pl_mouse_rel(0, 0, step, self.mouse_mask))
        return "break"

    def release_mouse(self):
        self.mouse_mask = 0
        self.abs_pending = None
        self._update_pad_footer()
        self._send(T_MOUSE_REL, pl_mouse_rel(0, 0, 0, 0))

    def center_mouse(self):
        self.guest_mouse = [SRC_W // 2, SRC_H // 2]
        self._move_cursor()
        self._update_pad_footer()
        self._send(T_MOUSE_ABS,
                   pl_mouse_abs(self.guest_mouse[0], self.guest_mouse[1],
                                self.mouse_mask, 0))

    # -- Log -------------------------------------------------------------
    def _build_log_panel(self, parent):
        panel = Panel(parent, "Log / Console")
        panel.grid(row=1, column=0, sticky="nsew", pady=(10, 0))
        body = panel.body

        head = tk.Frame(body, bg=COL_PANEL)
        head.pack(fill=tk.X, pady=(0, 6))
        self._btn(head, "Clear", self.clear_log, font=FONT_SMALL,
                  padx=8, pady=2).pack(side=tk.LEFT)
        self._check(head, "Auto-scroll", self.follow_var).pack(side=tk.LEFT,
                                                            padx=(10, 0))

        self.log = ScrolledText(body, height=7, wrap=tk.WORD,
                                font=FONT_MONO, state=tk.DISABLED,
                                bg="#0a0e13", fg=COL_TEXT,
                                insertbackground=COL_TEXT,
                                selectbackground=COL_ACCENT,
                                selectforeground=COL_ACCENT_FG,
                                relief=tk.FLAT, bd=0, highlightthickness=1,
                                highlightbackground=COL_EDGE)
        self.log.pack(fill=tk.BOTH, expand=True)
        try:
            self.log.vbar.config(bg=COL_PANEL2, troughcolor=COL_PANEL,
                                 activebackground=COL_KEY_HOVER,
                                 highlightthickness=0, bd=0,
                                 elementborderwidth=0, width=9,
                                 relief=tk.FLAT)
        except Exception:
            pass
        self.log.tag_configure("host", foreground=COL_MUTED)
        self.log.tag_configure("ok", foreground=COL_OK)
        self.log.tag_configure("warn", foreground=COL_WARN)
        self.log.tag_configure("err", foreground=COL_ERR)
        self.log.tag_configure("dev", foreground=COL_TEXT)
        self.log_lines = 0

    def _log(self, text, tag="host"):
        stamp = time.strftime("%H:%M:%S")
        self.log.config(state=tk.NORMAL)
        self.log.insert(tk.END, "[%s] %s\n" % (stamp, text), tag)
        self.log_lines += 1
        if self.log_lines > 800:
            self.log.delete("1.0", "200.0")
            self.log_lines -= 200
        self.log.config(state=tk.DISABLED)
        if self.follow_var.get():
            self.log.see(tk.END)

    def _term_out(self, text):
        if not text:
            return
        self.log.config(state=tk.NORMAL)
        self.log.insert(tk.END, text, "dev")
        self.log_lines += text.count("\n")
        if self.log_lines > 800:
            self.log.delete("1.0", "200.0")
            self.log_lines -= 200
        self.log.config(state=tk.DISABLED)
        if self.follow_var.get():
            self.log.see(tk.END)

    def clear_log(self):
        self.log.config(state=tk.NORMAL)
        self.log.delete("1.0", tk.END)
        self.log.config(state=tk.DISABLED)
        self.log_lines = 0

    # -- Virtual keyboard ------------------------------------------------
    def _build_keyboard(self):
        panel = Panel(self.root, "Virtual Keyboard")
        panel.pack(side=tk.BOTTOM, fill=tk.X, padx=12, pady=(0, 10))
        body = panel.body

        head = tk.Frame(body, bg=COL_PANEL)
        head.pack(fill=tk.X, pady=(0, 7))

        self._check(head, "Capture physical keyboard", self.capture_var,
                    self._toggle_capture).pack(side=tk.LEFT)
        self.mods_label = make_label(head, textvariable=self.mods_var,
                                     fg=COL_MUTED, font=FONT_SMALL)
        self.mods_label.pack(side=tk.LEFT, padx=(12, 0))
        make_label(head, "Click Shift/Ctrl/Alt to lock | F12 opens the on-board menu",
                   fg=COL_MUTED, font=FONT_SMALL).pack(side=tk.LEFT,
                                                       padx=(14, 0))

        self._btn(head, "Send", self.send_text, kind="primary",
                  font=FONT_SMALL, padx=10, pady=2).pack(side=tk.RIGHT)
        self.enter_entry = ttk.Entry(head, textvariable=self.text_var,
                                     width=26, font=FONT_MONO)
        self.enter_entry.pack(side=tk.RIGHT, padx=(6, 6))
        self.enter_entry.bind("<Return>", self._on_text_enter)
        make_label(head, "Send text", fg=COL_MUTED,
                   font=FONT_SMALL).pack(side=tk.RIGHT)
        self._check(head, "Trailing Enter", self.enter_var).pack(side=tk.RIGHT,
                                                           padx=(0, 8))

        grid = tk.Frame(body, bg=COL_PANEL)
        grid.pack(fill=tk.X)
        for col in range(19):
            grid.columnconfigure(col, weight=1, uniform="vk")
        for row in range(6):
            grid.rowconfigure(row, minsize=31)

        for key in VK_KEYS:
            widget = VKey(grid, key["label"])
            if key["kind"] == "key":
                widget.on_press = lambda k=key: self._vk_press(k)
            elif key["kind"] == "caps":
                widget.on_press = lambda k=key: self._caps_press(k)
            else:
                widget.on_press = lambda k=key: self._toggle_mod(k)
            widget.grid(row=key["row"], column=key["col"],
                        columnspan=key["span"], sticky="nsew",
                        padx=1, pady=1)
            if key["kind"] in self.mod_widgets:
                self.mod_widgets[key["kind"]].append(widget)
            if key["kind"] == "caps":
                self.caps_widgets.append(widget)

    def _set_caps(self, on):
        self.caps_lock = bool(on)
        for widget in self.caps_widgets:
            widget.set_locked(self.caps_lock)

    def _caps_press(self, key):
        self._set_caps(not self.caps_lock)
        self._vk_press(key)

    def _vk_press(self, key):
        mods = self._mods()
        ascii_code = _vk_ascii(key, bool(mods & 0x01), bool(mods & 0x02),
                               self.caps_lock)
        if mods & 0x04:
            ascii_code = 0          # DOS: Alt+key returns ASCII 0 + scancode
        scan = key["scan"]
        self._send(T_KEY, pl_key(1, scan, ascii_code, mods))
        self.root.after(35,
                        lambda s=scan, a=ascii_code, m=mods:
                        self._send(T_KEY, pl_key(0, s, a, m)))

    def _toggle_mod(self, key):
        name = key["kind"]
        self.lock_mods[name] = not self.lock_mods[name]
        for widget in self.mod_widgets[name]:
            widget.set_locked(self.lock_mods[name])
        self._sync_mods()

    def _mods(self):
        mods = 0
        if self.lock_mods["shift"] or self.phys_mods["shift"]:
            mods |= 0x01
        if self.lock_mods["ctrl"] or self.phys_mods["ctrl"]:
            mods |= 0x02
        if self.lock_mods["alt"] or self.phys_mods["alt"]:
            mods |= 0x04
        return mods

    def _sync_mods(self):
        """Sync the current modifier state to the firmware (updates BDA 0x417)."""
        self._send(T_KEY, pl_key(1, 0x2A, 0, self._mods()))
        self._update_mods_chip()

    def _update_mods_chip(self):
        parts = []
        for name, label in (("shift", "Shift"), ("ctrl", "Ctrl"),
                            ("alt", "Alt")):
            if self.lock_mods[name]:
                state = "locked"
            elif self.phys_mods[name]:
                state = "down"
            else:
                state = "off"
            parts.append("%s %s" % (label, state))
        self.mods_var.set(" | ".join(parts))

    def _on_text_enter(self, _event=None):
        self.send_text(with_enter=True)
        return "break"

    def send_text(self, with_enter=None):
        text = self.text_var.get()
        if not text:
            return
        if with_enter is None:
            with_enter = self.enter_var.get()
        if with_enter:
            text += "\n"
        if self._send(T_TEXT, pl_text(text)):
            self.text_var.set("")

    # -- Physical keyboard capture ---------------------------------------
    def _focus_is_text(self):
        try:
            widget = self.root.focus_get()
        except Exception:
            widget = None
        if widget is None:
            return False
        if isinstance(widget, (tk.Entry, tk.Text)):
            return True
        if ttk is not None and isinstance(widget, (ttk.Entry, ttk.Combobox)):
            return True
        return False

    def _toggle_capture(self):
        on = self.capture_var.get()
        if on:
            try:
                self.pad.focus_set()
            except Exception:
                pass
            self._log("Physical keyboard capture enabled: keys go straight to "
                      "DOS (Esc is sent too).", "warn")
        else:
            self._release_all_keys()
            self._log("Physical keyboard capture disabled.")

    def _mod_name(self, keysym):
        if keysym in SHIFT_KEYS:
            return "shift"
        if keysym in CTRL_KEYS:
            return "ctrl"
        if keysym in ALT_KEYS:
            return "alt"
        return None

    def _on_key_press(self, event):
        if not self.capture_var.get():
            return None
        if self._focus_is_text():
            return None
        keysym = normalize_keysym(event.keysym)
        if keysym in self.down_keysyms:
            return "break"          # ignore auto-repeat
        self.down_keysyms.add(keysym)
        if keysym == "Caps_Lock":
            self._set_caps(not self.caps_lock)
        mod_name = self._mod_name(keysym)
        if mod_name:
            self.phys_mods[mod_name] += 1
            self._sync_mods()
            return "break"
        mods = self._mods()
        mapped = translate_key(event.keysym, event.char,
                               bool(mods & 0x01), bool(mods & 0x02),
                               bool(mods & 0x04))
        if mapped:
            scan, ascii_code, frame_mods = mapped
            code = self._phys_ascii(event)
            if code is not None:
                ascii_code = code
            if frame_mods & 0x04:
                ascii_code = 0      # DOS: Alt+key returns ASCII 0 + scancode
            elif frame_mods & 0x02 and ascii_code:
                ascii_code = _ctrl_ascii(ascii_code)
            self._send(T_KEY, pl_key(1, scan, ascii_code, frame_mods))
        return "break"

    def _phys_ascii(self, event):
        """Character for a physical key, with virtual Shift lock applied
        (Windows' event.char does not know about it)."""
        char = event.char
        if not char:
            return None
        if self.lock_mods["shift"] and not self.phys_mods["shift"]:
            if "a" <= char <= "z":
                char = char.upper()
            else:
                char = _SHIFT_CHARS.get(char, char)
        code = ord(char)
        return code if 0 <= code <= 255 else None

    def _on_key_release(self, event):
        if not self.capture_var.get():
            return None
        keysym = normalize_keysym(event.keysym)
        if keysym not in self.down_keysyms:
            return "break"
        self.down_keysyms.discard(keysym)
        mod_name = self._mod_name(keysym)
        if mod_name:
            self.phys_mods[mod_name] = max(0, self.phys_mods[mod_name] - 1)
            self._sync_mods()
            return "break"
        mods = self._mods()
        mapped = translate_key(event.keysym, "",
                               bool(mods & 0x01), bool(mods & 0x02),
                               bool(mods & 0x04))
        if mapped:
            scan = mapped[0]
            self._send(T_KEY, pl_key(0, scan, 0, mods))
        return "break"

    def _on_focus_out(self, _event=None):
        if not self.capture_var.get():
            return
        try:
            focus = self.root.focus_get()
        except Exception:
            focus = None
        if focus is None:
            self._release_all_keys()

    def _release_all_keys(self):
        mods = self._mods()
        for keysym in list(self.down_keysyms):
            mapped = translate_key(keysym, "", bool(mods & 1),
                                   bool(mods & 2), bool(mods & 4))
            if mapped:
                self._send(T_KEY, pl_key(0, mapped[0], 0, mods))
        self.down_keysyms.clear()
        self.phys_mods = {"shift": 0, "ctrl": 0, "alt": 0}
        self._sync_mods()

    # -- Run status panel ------------------------------------------------
    def _build_status_panel(self):
        panel = Panel(self.main_frame, "Run Status")
        panel.grid(row=0, column=2, sticky="nsew")
        body = panel.body
        body.columnconfigure(1, weight=1)
        body.columnconfigure(3, weight=1)

        self.st_vars = {
            "csip": tk.StringVar(value="-"),
            "state": tk.StringVar(value="-"),
            "ax": tk.StringVar(value="-"),
            "bx": tk.StringVar(value="-"),
            "cx": tk.StringVar(value="-"),
            "dx": tk.StringVar(value="-"),
            "video": tk.StringVar(value="-"),
            "gfx": tk.StringVar(value="-"),
            "mouse": tk.StringVar(value="-"),
            "mips": tk.StringVar(value="-"),
            "card": tk.StringVar(value="-"),
            "sound": tk.StringVar(value="-"),
            "proto": tk.StringVar(value="-"),
            "rx": tk.StringVar(value="-"),
            "uptime": tk.StringVar(value="-"),
            "fw": tk.StringVar(value="-"),
            "zoom": tk.StringVar(value="-"),
            "div": tk.StringVar(value="-"),
            "view": tk.StringVar(value="-"),
            "src": tk.StringVar(value="-"),
            "adapter": tk.StringVar(value="-"),
            "health": tk.StringVar(value="-"),
            "frames": tk.StringVar(value="-"),
            "fps": tk.StringVar(value="-"),
            "sd_mode": tk.StringVar(value="-"),
            "sram_bw": tk.StringVar(value="-"),
        }
        rows = [
            (("CS:IP", "csip"), ("State", "state")),
            (("AX", "ax"), ("BX", "bx")),
            (("CX", "cx"), ("DX", "dx")),
            (("Video", "video"), ("Gfx", "gfx")),
            (("Mouse", "mouse"), ("MIPS", "mips")),
            (("Disk", "card"), ("Sound", "sound")),
            (("Proto", "proto"), ("RX", "rx")),
            (("Uptime", "uptime"), ("Firmware", "fw")),
        ]

        def cell(row, col, label, key):
            make_label(body, label, fg=COL_MUTED, font=FONT_SMALL,
                       anchor="w", width=5).grid(
                row=row, column=col, sticky="w", pady=1)
            make_label(body, textvariable=self.st_vars[key], fg=COL_TEXT,
                       font=FONT_MONO, anchor="w").grid(
                row=row, column=col + 1, sticky="w", padx=(4, 10), pady=1)

        row = 0
        for (label1, key1), (label2, key2) in rows:
            cell(row, 0, label1, key1)
            cell(row, 2, label2, key2)
            row += 1
        tk.Frame(body, bg=COL_EDGE, height=1).grid(
            row=row, column=0, columnspan=4, sticky="ew", pady=(7, 5))
        row += 1
        make_label(body, "Screen / LITE", fg=COL_ACCENT,
                   font=FONT_PANEL, anchor="w").grid(
            row=row, column=0, columnspan=4, sticky="w", pady=(0, 3))
        row += 1
        lite_rows = [
            (("Scale", "zoom"), ("Div", "div")),
            (("View", "view"), ("Source", "src")),
            (("Adapter", "adapter"), ("Health", "health")),
            (("Frames", "frames"), ("FPS", "fps")),
        ]
        for (label1, key1), (label2, key2) in lite_rows:
            cell(row, 0, label1, key1)
            cell(row, 2, label2, key2)
            row += 1

        tk.Frame(body, bg=COL_EDGE, height=1).grid(
            row=row, column=0, columnspan=4, sticky="ew", pady=(7, 5))
        row += 1
        make_label(body, "Training / Storage", fg=COL_ACCENT,
                   font=FONT_PANEL, anchor="w").grid(
            row=row, column=0, columnspan=4, sticky="w", pady=(0, 3))
        row += 1
        for label, key in (("TF card", "sd_mode"), ("SRAM", "sram_bw")):
            make_label(body, label, fg=COL_MUTED, font=FONT_SMALL,
                       anchor="w", width=5).grid(row=row, column=0,
                                                 sticky="w", pady=1)
            make_label(body, textvariable=self.st_vars[key], fg=COL_TEXT,
                       font=FONT_MONO, anchor="w").grid(
                row=row, column=1, columnspan=3, sticky="w",
                padx=(4, 0), pady=1)
            row += 1

    def _reset_status_panel(self):
        for var in self.st_vars.values():
            var.set("-")

    def _refresh_panel(self):
        status = self.status
        if status is not None:
            self.st_vars["csip"].set("%04X:%04X" % (status.cs, status.ip))
            if status.paused:
                state = "Paused"
            elif status.running:
                state = "Running"
            else:
                state = "Halted"
            self.st_vars["state"].set(state)
            self.st_vars["ax"].set("%04Xh" % status.ax)
            self.st_vars["bx"].set("%04Xh" % status.bx)
            self.st_vars["cx"].set("%04Xh" % status.cx)
            self.st_vars["dx"].set("%04Xh" % status.dx)
            self.st_vars["video"].set("%02Xh" % status.video_mode)
            self.st_vars["gfx"].set("graphics" if status.video_graphics else "text")
            self.st_vars["mouse"].set("%d,%d [%d]" %
                                      (status.mouse_x, status.mouse_y,
                                       status.mouse_buttons))
            self.st_vars["mips"].set("%.2f" % (status.mips_x100 / 100.0))
            if status.card_present:
                mb = status.card_blocks * 512.0 / (1024.0 * 1024.0)
                self.st_vars["card"].set("%.1f MB" % mb)
            else:
                self.st_vars["card"].set("none")
            self.st_vars["sound"].set(fmt_sound(status.sound_activity))
            self.st_vars["proto"].set(fmt_mode(status.proto_mode))
            self.st_vars["rx"].set("%d" % status.rx_overflow)
            self.st_vars["uptime"].set(fmt_uptime(status.uptime_ms))
            self.st_vars["fw"].set("0x%08X" % status.fw_version)
            self.mode_var.set("Mode: " + fmt_mode(status.proto_mode))
            self.paused = bool(status.paused)
            self._apply_pause_ui()

            # Boot-time training results carried in STATUS v2.
            if status.sd_bus == 1:
                sd_text = "SDIO %dbit" % (4 if status.sd_wide else 1)
                if status.sd_clk_khz:
                    sd_text += " %dMHz" % int(round(status.sd_clk_khz / 1000.0))
            elif status.sd_bus == 2:
                sd_text = "SPI delay %d" % status.sd_spi_delay
            else:
                sd_text = "No card"
            if status.sd_read_kbps:
                sd_text += " %dKB/s" % status.sd_read_kbps
            self.st_vars["sd_mode"].set(sd_text)
            if status.sram_read_mbs or status.sram_write_mbs:
                self.st_vars["sram_bw"].set("read %d / write %d MB/s" %
                                            (status.sram_read_mbs,
                                             status.sram_write_mbs))
            else:
                self.st_vars["sram_bw"].set("-")

        lite = self.lite
        if lite is not None:
            self.st_vars["zoom"].set("%s (%d)" %
                                     (SCALE_NAMES.get(lite.scale_mode, "?"),
                                      lite.scale_mode))
            self.st_vars["div"].set("%d" % lite.div)
            self.st_vars["view"].set("%d, %d" % (lite.view_x, lite.view_y))
            self.st_vars["src"].set("%dx%d" % (lite.src_w, lite.src_h))
            self.st_vars["adapter"].set(
                "%s (%d)" % (ADAPTER_NAMES.get(lite.adapter, "?"),
                             lite.adapter))
            problems = []
            if not lite.lcd_ok:
                problems.append("LCDx")
            if not lite.sram_ok:
                problems.append("SRAMx")
            if not lite.sd_ok:
                problems.append("SD none")
            self.st_vars["health"].set(
                "OK" if not problems else " ".join(problems))
            self.st_vars["frames"].set("%d" % lite.frames)
            self.st_vars["fps"].set("%.1f" % (lite.fps_x10 / 10.0))

    # ------------------------------------------------------------------
    # Serial connection
    # ------------------------------------------------------------------
    def refresh_ports(self):
        ports = SerialLink.available_ports()
        current = self.port_var.get()
        self.port_combo["values"] = ports
        if current in ports:
            self.port_var.set(current)
        elif ports:
            self.port_var.set(ports[0])
        else:
            self.port_var.set("")

    def toggle_connect(self):
        if self.connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.port_var.get()
        if not port:
            messagebox.showwarning("No serial port",
                                   "No serial port detected. Connect the board "
                                   "and click \"Refresh\".")
            return
        self._set_led("wait", "Opening port")
        try:
            self.link.open(port, self.baud)
        except LinkError as exc:
            self._set_led("error", "Error")
            self._log(str(exc), "err")
            messagebox.showerror("Connection failed", str(exc))
            return
        self.connected = True
        self.connect_btn.config(text="Disconnect")
        self.port_combo.config(state="disabled")
        self.refresh_btn.config(state="disabled")
        self._set_led("wait", "Handshaking")
        self.status = None
        self.lite = None
        self.lite_init_done = False
        self.train_logged = False
        self.paused = False
        self._apply_pause_ui()
        self.mouse_mask = 0
        self.phys_mods = {"shift": 0, "ctrl": 0, "alt": 0}
        self.down_keysyms.clear()
        self.lock_mods = {"shift": False, "ctrl": False, "alt": False}
        for name, widgets in self.mod_widgets.items():
            for widget in widgets:
                widget.set_locked(False)
        self._set_caps(False)
        self._update_mods_chip()
        self._send(T_HELLO, pl_hello("stm86-lite-host"))
        self.last_status_req = 0.0
        self._log("Opened %s, 115200 8N1" % port, "ok")
        self._log("DTR/RTS kept deasserted so the on-board auto-ISP circuit "
                  "does not pull BOOT0 low.", "host")

    def disconnect(self):
        # Clear connected first so a failing _send does not re-enter _drop_link
        # recursively.
        was_connected = self.connected
        self.connected = False
        if was_connected:
            try:
                self.link.send(T_MOUSE_REL, pl_mouse_rel(0, 0, 0, 0))
            except LinkError:
                pass
        self.link.close()
        self.mouse_mask = 0
        self.down_keysyms.clear()
        self.phys_mods = {"shift": 0, "ctrl": 0, "alt": 0}
        self._set_caps(False)
        self.status = None
        self.lite = None
        self.lite_init_done = False
        self.connect_btn.config(text="Connect")
        self.port_combo.config(state="readonly")
        self.refresh_btn.config(state="normal")
        self._set_led("off", "Disconnected")
        self.mode_var.set("Mode: -")
        self._reset_status_panel()
        self._log("Serial port disconnected.", "warn")

    def _drop_link(self, message):
        if self.closing:
            self.connected = False
            self.link.close()
            return
        was_connected = self.connected
        self.disconnect()
        self._set_led("error", "Error")
        if was_connected and message:
            self._log(message, "err")
            messagebox.showwarning("Serial port error", message)

    def _send(self, ftype, payload=b""):
        if not self.connected:
            return False
        try:
            self.link.send(ftype, payload)
        except LinkError as exc:
            self._drop_link(str(exc))
            return False
        return True

    # ------------------------------------------------------------------
    # Event loop
    # ------------------------------------------------------------------
    def _poll_events(self):
        if self.closing:
            return
        try:
            while True:
                kind, data = self.events.get_nowait()
                if kind == "frame":
                    self._handle_frame(data)
                elif kind == "error":
                    self._drop_link(str(data))
                elif kind == "crc_error":
                    self._log("Total CRC errors: %d" % data, "warn")
        except queue.Empty:
            pass
        self.root.after(self.POLL_MS, self._poll_events)

    def _handle_frame(self, frame):
        ftype = frame.type
        payload = frame.payload
        if ftype == T_TERM_DATA:
            self._term_out(payload.decode("latin-1", "replace"))
        elif ftype == T_LOG:
            self._log("On-board: " +
                      payload.decode("latin-1", "replace").strip(), "dev")
        elif ftype == T_COM_TX:
            text = payload.decode("latin-1", "replace").replace("\r", "")
            self._log("Serial: " + text, "dev")
        elif ftype == T_ACK:
            if len(payload) >= 2 and payload[1] != 0:
                self._log("NACK: type=0x%02X result=%d" %
                          (payload[0], payload[1]), "warn")
            self._set_led("ok", "Online")
        elif ftype == T_NACK:
            if len(payload) >= 2:
                self._log("NACK: type=0x%02X result=%d" %
                          (payload[0], payload[1]), "warn")
            else:
                self._log("NACK received", "warn")
            self._set_led("warn", "NACK")
        elif ftype == T_PONG:
            if len(payload) >= 12:
                cookie, uptime, mips_x10 = struct.unpack_from("<III", payload)
                self._log("PONG cookie=0x%08X uptime=%s MIPS=%.1f" %
                          (cookie, fmt_uptime(uptime), mips_x10 / 10.0), "ok")
        elif ftype == T_HELLO_ACK:
            try:
                ack = HelloAck(payload)
            except ValueError as exc:
                self._log("Malformed HELLO_ACK: %s" % exc, "err")
                return
            self._set_led("ok", "Online")
            self.mode_var.set("Mode: " + fmt_mode(ack.mode))
            self._log("Handshake OK | firmware 0x%08X | max payload %d | "
                      "version %d" %
                      (ack.fw_version, ack.max_payload, ack.proto_ver), "ok")
            if not self.lite_init_done:
                self.lite_init_done = True
                self.view_xy = (0, 0)
                self._send(T_VIEW, pl_view_simple(VIEW_HOME))
            self._sync_mods()
        elif ftype == T_STATUS:
            try:
                self.status = Status(payload)
            except ValueError as exc:
                self._log("Malformed STATUS: %s" % exc, "err")
                return
            self.guest_mouse = [self.status.mouse_x, self.status.mouse_y]
            self._move_cursor()
            self._update_pad_footer()
            self._refresh_panel()
            if not self.train_logged and (self.status.sd_bus or
                                          self.status.sram_read_mbs):
                self.train_logged = True
                st = self.status
                if st.sd_bus == 1:
                    sd = "SDIO %dbit %dMHz %dKB/s" % (
                        4 if st.sd_wide else 1, st.sd_clk_khz // 1000,
                        st.sd_read_kbps)
                elif st.sd_bus == 2:
                    sd = "SPI delay %d %dKB/s" % (st.sd_spi_delay,
                                                  st.sd_read_kbps)
                else:
                    sd = "No card"
                self._log("Training results: TF %s | SRAM read %d / write %d "
                          "MB/s" %
                          (sd, st.sram_read_mbs, st.sram_write_mbs), "ok")
        elif ftype == T_LITE_STATUS:
            try:
                self.lite = LiteStatus(payload)
            except ValueError as exc:
                self._log("Malformed LITE_STATUS: %s" % exc, "err")
                return
            self.view_xy = (self.lite.view_x, self.lite.view_y)
            self.scale_seg.set(self.lite.scale_mode)
            self._refresh_panel()
        else:
            self._log("Unknown frame type=0x%02X len=%d" %
                      (ftype, len(payload)), "warn")

    def _tick(self):
        if self.closing:
            return
        now = time.monotonic()
        if self.connected and (now - self.last_status_req) >= 0.5:
            self.last_status_req = now
            self._send(T_GET_STATUS)
        self.root.after(self.STATUS_MS, self._tick)

    # ------------------------------------------------------------------
    # Close
    # ------------------------------------------------------------------
    def on_close(self):
        self.closing = True
        try:
            if self.connected:
                self._release_all_keys()
                self._send(T_MOUSE_REL, pl_mouse_rel(0, 0, 0, 0))
        except Exception:
            pass
        self.link.close()
        self.root.destroy()


# ---------------------------------------------------------------------------
# Self-test (needs no hardware, pyserial or tkinter)
# ---------------------------------------------------------------------------
def host_frame_samples():
    """A sample of every Host -> Device frame the host can send."""
    samples = [
        (T_HELLO, pl_hello("stm86-lite-host")),
        (T_PING, pl_ping(0xDEADBEEF)),
        (T_SET_MODE, pl_set_mode(MODE_HID)),
        (T_SET_MODE, pl_set_mode(MODE_TERM)),
        (T_GET_STATUS, b""),
        (T_KEY, pl_key(1, 0x1E, ord("a"), 0)),
        (T_KEY, pl_key(0, 0x1E, ord("a"), 0)),
        (T_MOUSE_REL, pl_mouse_rel(-12, 7, -1, 0x01)),
        (T_MOUSE_ABS, pl_mouse_abs(639, 399, 0x05, 0)),
        (T_TEXT, pl_text("dir\r")),
        (T_KEY_RELEASE, b""),
        (T_RESET, b""),
        (T_BEEP, pl_beep(880, 120)),
    ]
    for payload in (pl_view_scale(1), pl_view_pan(-32, 64),
                    pl_view_abs(123, 45), pl_view_simple(3),
                    pl_view_simple(4), pl_view_simple(5)):
        samples.append((T_VIEW, payload))
    return samples


def run_selftest():
    # 1. CRC check vector: CRC16-CCITT-FALSE("123456789") = 0x29B1
    assert crc16_ccitt(b"123456789") == 0x29B1, "CRC check vector failed"
    assert crc16_ccitt(b"") == 0xFFFF, "CRC of empty input must be init value"

    samples = host_frame_samples()
    assert len(samples) >= 18, "expected a sample for every host frame type"

    # 2. Round trip: build -> parse, checking type/seq/payload and frame layout.
    parser = FrameParser()
    stream = bytearray(b"\x00\x11\xA5\x00noise")
    for index, (ftype, payload) in enumerate(samples):
        seq = index + 1
        raw = build_frame(ftype, seq, payload)
        assert raw[0] == SOF1 and raw[1] == SOF2, "bad SOF"
        assert raw[2] == PROTO_VER, "bad version"
        assert raw[3] == ftype, "bad type byte"
        assert raw[4] == seq, "bad seq byte"
        assert (raw[5] | (raw[6] << 8)) == len(payload), "bad length field"
        assert len(raw) == len(payload) + FRAME_OVERHEAD, "bad frame size"
        crc_rx = raw[-2] | (raw[-1] << 8)
        assert crc_rx == crc16_ccitt(raw[2:-2]), "bad CRC field"
        stream.extend(raw)
    frames = parser.feed(bytes(stream))
    assert len(frames) == len(samples), \
        "parsed %d frames, expected %d" % (len(frames), len(samples))
    for frame, (ftype, payload), index in zip(frames, samples,
                                              range(len(samples))):
        assert frame.type == ftype, "type round trip"
        assert frame.seq == index + 1, "seq round trip"
        assert frame.payload == payload, "payload round trip"

    # 3. Feeding byte by byte must yield the same frames.
    parser = FrameParser()
    collected = []
    for byte in build_frame(T_TEXT, 7, b"echo hi\r"):
        collected.extend(parser.feed(bytes((byte,))))
    assert len(collected) == 1, "byte-wise feed lost the frame"
    assert collected[0].payload == b"echo hi\r"

    # 4. A bad frame is dropped and the good frame after it still parses.
    good = build_frame(T_PING, 9, pl_ping(0x01020304))
    bad = bytearray(good)
    bad[-1] ^= 0xFF
    parser = FrameParser()
    out = parser.feed(bytes(bad) + good)
    assert parser.crc_errors == 1, "corrupted frame not detected"
    assert len(out) == 1 and out[0].type == T_PING and out[0].seq == 9

    # 5. Oversized payloads must be rejected.
    try:
        build_frame(T_TEXT, 1, b"x" * (MAX_PAYLOAD + 1))
    except ValueError:
        pass
    else:
        raise AssertionError("oversized payload was accepted")
    assert len(build_frame(T_TEXT, 1, b"x" * MAX_PAYLOAD)) == \
        MAX_PAYLOAD + FRAME_OVERHEAD

    # 6. Device payload decoding.
    status_payload = bytearray(54)
    struct.pack_into("<III", status_payload, 0, 0x00010000, 3723000, 47)
    struct.pack_into("<HH", status_payload, 12, 0x1234, 0x5678)
    struct.pack_into("<HHHH", status_payload, 16, 1, 2, 3, 4)
    status_payload[24] = 0x13
    status_payload[25] = 1
    status_payload[26] = 1
    status_payload[33] = 1
    struct.pack_into("<I", status_payload, 34, 2 * 2048)
    struct.pack_into("<I", status_payload, 45, 123)
    status_payload[49] = 0x01
    status = Status(bytes(status_payload))
    assert status.cs == 0x1234 and status.ip == 0x5678
    assert status.video_mode == 0x13
    assert status.mips_x100 == 123
    assert fmt_uptime(status.uptime_ms) == "1:02:03"
    assert fmt_video(0x13).startswith("13h")
    assert status.sd_bus == 0 and status.sd_read_kbps == 0

    # STATUS v2: training results ride in bytes 54..63.
    status64 = bytearray(status_payload)
    status64.extend(b"\x00" * 10)
    status64[54] = 1
    status64[55] = 1
    struct.pack_into("<HH", status64, 56, 24000, 1234)
    struct.pack_into("<HH", status64, 60, 85, 80)
    status2 = Status(bytes(status64))
    assert status2.sd_bus == 1 and status2.sd_wide == 1
    assert status2.sd_clk_khz == 24000 and status2.sd_read_kbps == 1234
    assert status2.sram_read_mbs == 85 and status2.sram_write_mbs == 80

    lite_payload = bytearray(24)
    lite_payload[0] = 2
    lite_payload[1] = 2
    struct.pack_into("<HH", lite_payload, 2, 160, 100)
    struct.pack_into("<HH", lite_payload, 6, 640, 400)
    lite_payload[10] = 3
    lite_payload[11] = 1
    lite_payload[12] = 1
    lite_payload[13] = 0
    struct.pack_into("<I", lite_payload, 14, 1000)
    struct.pack_into("<I", lite_payload, 18, 55)
    struct.pack_into("<H", lite_payload, 22, 60)
    lite = LiteStatus(bytes(lite_payload))
    assert (lite.view_x, lite.view_y) == (160, 100)
    assert (lite.src_w, lite.src_h) == (640, 400)
    assert lite.adapter == 3 and lite.sd_ok == 0
    assert lite.fps_x10 == 60

    hello_payload = struct.pack("<IIHBBxx", 0x00010000, 0xFF, 1024, 1, 1)
    ack = HelloAck(hello_payload)
    assert ack.max_payload == 1024 and ack.mode == 1 and ack.proto_ver == 1

    # 7. Spot-check canonical scancodes.
    expected = {
        "Escape": 0x01, "1": 0x02, "0": 0x0B, "BackSpace": 0x0E,
        "Tab": 0x0F, "q": 0x10, "p": 0x19, "Return": 0x1C,
        "Control_L": 0x1D, "a": 0x1E, "l": 0x26, "Shift_L": 0x2A,
        "z": 0x2C, "m": 0x32, "Shift_R": 0x36, "Alt_L": 0x38,
        "space": 0x39, "F1": 0x3B, "F10": 0x44, "Num_Lock": 0x45,
        "Up": 0x48, "Left": 0x4B, "Right": 0x4D, "Down": 0x50,
        "Delete": 0x53, "F11": 0x57, "F12": 0x58,
    }
    for keysym, scancode in expected.items():
        assert KEYMAP[keysym][0] == scancode, "scancode mismatch for " + keysym
    assert translate_key("A", "A", True, False, False) == (0x1E, ord("A"), 0x01)
    assert translate_key("Up", "", False, True, False) == (0x48, 0, 0x02)

    # 8. Virtual keyboard layout: no overlaps, all required keys present,
    #    Shift/Ctrl characters correct.
    assert len(VK_KEYS) >= 70, "virtual keyboard too small"
    occupied = set()
    for key in VK_KEYS:
        for col in range(key["col"], key["col"] + key["span"]):
            cell = (key["row"], col)
            assert cell not in occupied, "overlapping key at %s" % (cell,)
            occupied.add(cell)
    by_scan = {}
    for key in VK_KEYS:
        by_scan.setdefault(key["scan"], key)
    for scan in (0x01, 0x0E, 0x0F, 0x1C, 0x1D, 0x2A, 0x36, 0x38, 0x39,
                 0x48, 0x50, 0x4B, 0x4D, 0x47, 0x4F, 0x49, 0x51, 0x52,
                 0x53, 0x3B, 0x44, 0x57, 0x58):
        assert scan in by_scan, "missing key 0x%02X" % scan
    a_key = by_scan[0x1E]
    assert _vk_ascii(a_key, False, False) == ord("a")
    assert _vk_ascii(a_key, True, False) == ord("A")
    assert _vk_ascii(a_key, False, True) == 0x01
    assert _vk_ascii(a_key, False, False, True) == ord("A")
    assert _vk_ascii(a_key, True, False, True) == ord("a")
    assert _vk_ascii(by_scan[0x02], True, False) == ord("!")
    assert _ctrl_ascii(ord("c")) == 0x03
    assert _ctrl_ascii(ord("[")) == 0x1B

    print("SELFTEST OK")
    return 0


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def main(argv=None):
    parser = argparse.ArgumentParser(
        description="STM-86 LITE host tool (virtual keyboard / touchpad / "
                    "serial console)")
    parser.add_argument("--selftest", action="store_true",
                        help="run the protocol self-test and exit")
    parser.add_argument("--port", default="",
                        help="serial port to connect to on startup, e.g. COM3")
    parser.add_argument("--baud", type=int, default=115200,
                        help="baud rate (default 115200)")
    args = parser.parse_args(argv)

    if args.selftest:
        return run_selftest()

    if not TK_OK:
        sys.stderr.write("tkinter is not available in this Python; cannot "
                         "start the graphical interface.\n")
        return 1

    root = tk.Tk()
    app = HostApp(root, baud=args.baud)
    if args.port:
        app.port_var.set(args.port)
        root.after(250, app.connect)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
