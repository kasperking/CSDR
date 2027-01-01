#!/usr/bin/env python3
"""
flash_tool.py  –  NOR flash programmer for CSDR over USB CDC binary protocol.

Usage examples:
  python flash_tool.py COM5 chip-id
  python flash_tool.py COM5 read  0x008000 256 logo_first256.bin
  python flash_tool.py COM5 write 0x100000 mydata.bin        (free area: >= 0x0C0000)
  python flash_tool.py COM5 erase 0x100000 4096
  python flash_tool.py COM5 logo-upload  boot_logo.png        (resized to 480x320, aspect not kept)
  python flash_tool.py COM5 logo-download logo_out.png
  python flash_tool.py COM5 logo-erase                        (back to built-in splash)
  python flash_tool.py COM5 logo-erase --backup logo_old.png

  Raw write/erase refuse to touch a region the firmware uses (settings,
  calibration, logo, TX unlock, ATU, SWR cal, license — FLASH_REGIONS
  below, mirrors w25q.h) unless --force is given.

Dependencies:
  pip install pyserial pillow
"""

import argparse
import struct
import sys
import time

import serial

try:
    from PIL import Image
    HAS_PIL = True
except ImportError:
    HAS_PIL = False

# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------
MAGIC             = 0xFF
CMD_READ          = 0x01
CMD_WRITE         = 0x02
CMD_SECTOR_ERASE  = 0x03
CMD_CHIP_ID       = 0x04
CMD_BLOCK64_ERASE = 0x05
CMD_READ_SR1      = 0x06
CMD_WRITE_SR1     = 0x07

STATUS_OK         = 0x00
STATUS_ERR_FLASH  = 0x01
STATUS_ERR_ADDR   = 0x02
STATUS_ERR_LEN    = 0x03
STATUS_ERR_CMD    = 0x04

STATUS_NAMES = {
    STATUS_OK:        "OK",
    STATUS_ERR_FLASH: "ERR_FLASH",
    STATUS_ERR_ADDR:  "ERR_ADDR",
    STATUS_ERR_LEN:   "ERR_LEN",
    STATUS_ERR_CMD:   "ERR_CMD",
}

MAX_PAGE       = 256          # bytes per read or write
SECTOR_SIZE    = 4096         # bytes
BLOCK64_SIZE   = 65536        # bytes
FLASH_SIZE     = 16 * 1024 * 1024   # largest the 24-bit address reaches

# Flash layout (mirrors w25q.h)
FLASH_ADDR_SETTINGS    = 0x000000   # 16KB zone (0x000000-0x003FFF)
FLASH_ADDR_BAND_CAL    = 0x004000   # 16KB zone (0x004000-0x007FFF)
FLASH_ADDR_LOGO        = 0x008000   # 300KB max (0x008000-0x052FFF, up to 480×320×2)
FLASH_ADDR_LOGO_END    = 0x053000   # first byte AFTER the logo area
LOGO_W, LOGO_H         = 480, 320   # firmware reads the logo as LCD_W×LCD_H scanlines
FLASH_ADDR_FONT_DATA   = 0x058000   # 32KB zone (0x058000-0x05FFFF), unused since fonts
                                    # are compiled in (AA fonts); kept as logo upper bound
FLASH_ADDR_FREE        = 0x0C0000   # not used by firmware from here on

# Regions in use (start, end-exclusive, name) — keep in step with w25q.h
FLASH_REGIONS = [
    (0x000000, 0x004000, "Settings"),
    (0x004000, 0x008000, "Band cal + TX IQ cal"),
    (0x008000, 0x053000, "Boot logo"),
    # unused now, but firmware before 2027-01 runs its FFT from here
    (0x060000, 0x068000, "FFT tables of older firmware"),
    (0x068000, 0x069000, "TX unlock audit log"),
    (0x069000, 0x06A000, "ATU memory"),
    (0x06A000, 0x06B000, "SWR cal"),
    (0x06B000, 0x06C000, "TX unlock license"),
    (0x080000, 0x0C0000, "FT8 logbook"),
]


def regions_touched(addr: int, length: int, erase: bool = True):
    """Names of in-use regions hit by an operation on [addr, addr+length).
    erase=True rounds to whole 4 KB sectors, as erase_range does."""
    if length <= 0:
        return []
    start, end = addr, addr + length
    if erase:
        start = (addr // SECTOR_SIZE) * SECTOR_SIZE
        end   = ((addr + length - 1) // SECTOR_SIZE + 1) * SECTOR_SIZE
    return [name for (r0, r1, name) in FLASH_REGIONS if start < r1 and end > r0]

# Timeouts
RESP_TIMEOUT_NORMAL = 2.0    # seconds — read / write / chip-id
RESP_TIMEOUT_ERASE  = 3.0    # seconds — sector erase (max 400 ms per chip spec)
RESP_TIMEOUT_B64    = 5.0    # seconds — 64 KB block erase (max 2 s per chip spec)


class FlashProtoError(Exception):
    pass


class FlashTool:
    def __init__(self, port: str):
        self.ser = serial.Serial(port, baudrate=115200, timeout=RESP_TIMEOUT_NORMAL)
        time.sleep(0.05)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    # -----------------------------------------------------------------------
    # Low-level frame I/O
    # -----------------------------------------------------------------------
    def _send(self, cmd: int, addr: int, payload: bytes,
              timeout: float = RESP_TIMEOUT_NORMAL,
              wire_dlen: int = -1) -> tuple:
        """Send one request frame and return (status, response_data).

        wire_dlen: if >= 0, overrides the DLEN header field.  Used for READ
        where DLEN encodes the requested byte count (no payload).
        """
        dlen = wire_dlen if wire_dlen >= 0 else len(payload)
        frame = bytes([
            MAGIC, cmd,
            (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF,
            (dlen >> 8) & 0xFF, dlen & 0xFF,
        ]) + payload

        self.ser.timeout = timeout
        self.ser.reset_input_buffer()
        self.ser.write(frame)

        # Response header: magic(1) status(1) rlen(2)
        hdr = self.ser.read(4)
        if len(hdr) < 4:
            raise FlashProtoError(
                f"Timeout waiting for response (got {len(hdr)}/4 bytes)")
        if hdr[0] != MAGIC:
            raise FlashProtoError(f"Bad magic in response: 0x{hdr[0]:02X}")

        status = hdr[1]
        rlen   = (hdr[2] << 8) | hdr[3]

        data = b""
        if rlen > 0:
            data = self.ser.read(rlen)
            if len(data) < rlen:
                raise FlashProtoError(
                    f"Truncated response data ({len(data)}/{rlen})")

        if status != STATUS_OK:
            name = STATUS_NAMES.get(status, f"0x{status:02X}")
            raise FlashProtoError(f"Device returned {name}")

        return status, data

    # -----------------------------------------------------------------------
    # High-level operations
    # -----------------------------------------------------------------------
    def chip_id(self) -> int:
        _, data = self._send(CMD_CHIP_ID, 0, b"")
        return struct.unpack(">I", data)[0]

    def check_range(self, addr: int, length: int):
        """ValueError unless [addr, addr+length) lies within the fitted chip."""
        code = self.chip_id() & 0xFF                # JEDEC capacity: 2^code bytes
        size = 1 << code if 0x10 <= code <= 0x18 else FLASH_SIZE
        if length <= 0:
            raise ValueError("length must be above 0")
        if addr < 0 or addr + length > size:
            raise ValueError(f"0x{addr:06X}+{length} is past the end of the "
                             f"{size >> 20} MB flash chip")

    def read(self, addr: int, length: int) -> bytes:
        """Read `length` bytes starting at `addr` (handles chunking).

        READ frame: DLEN in the header encodes bytes to return; no payload.
        """
        result = bytearray()
        while length > 0:
            chunk = min(length, MAX_PAGE)
            _, data = self._send(CMD_READ, addr, b"", wire_dlen=chunk)
            if len(data) != chunk:
                raise FlashProtoError(
                    f"Short read: expected {chunk}, got {len(data)}")
            result.extend(data)
            addr   += chunk
            length -= chunk
        return bytes(result)

    def sector_erase(self, addr: int):
        """Erase one 4 KB sector at `addr` (must be sector-aligned)."""
        if addr % SECTOR_SIZE:
            raise ValueError(f"Address 0x{addr:06X} not 4 KB aligned")
        self._send(CMD_SECTOR_ERASE, addr, b"", timeout=RESP_TIMEOUT_ERASE)

    def block64_erase(self, addr: int):
        """Erase one 64 KB block at `addr` (must be 64 KB aligned)."""
        if addr % BLOCK64_SIZE:
            raise ValueError(f"Address 0x{addr:06X} not 64 KB aligned")
        self._send(CMD_BLOCK64_ERASE, addr, b"", timeout=RESP_TIMEOUT_B64)

    def write_page(self, addr: int, data: bytes):
        """Write up to 256 bytes at `addr` (no auto-erase)."""
        if len(data) > MAX_PAGE:
            raise ValueError(f"Payload too large: {len(data)} > {MAX_PAGE}")
        self._send(CMD_WRITE, addr, data)

    def erase_range(self, addr: int, length: int, verbose: bool = True):
        """Erase all sectors covering [addr, addr+length).
        Uses 64 KB block erase where possible."""
        if length <= 0:             # the rounding below would take a whole sector
            raise ValueError("nothing to erase: length must be above 0")
        start = (addr // SECTOR_SIZE) * SECTOR_SIZE
        end   = ((addr + length - 1) // SECTOR_SIZE + 1) * SECTOR_SIZE
        pos   = start
        total = end - start
        done  = 0

        while pos < end:
            if pos % BLOCK64_SIZE == 0 and (end - pos) >= BLOCK64_SIZE:
                if verbose:
                    print(f"  erase 64K block @ 0x{pos:06X}  "
                          f"({done*100//total:3d}%)", end="\r", flush=True)
                self.block64_erase(pos)
                done += BLOCK64_SIZE
                pos  += BLOCK64_SIZE
            else:
                if verbose:
                    print(f"  erase 4K sector @ 0x{pos:06X}  "
                          f"({done*100//total:3d}%)", end="\r", flush=True)
                self.sector_erase(pos)
                done += SECTOR_SIZE
                pos  += SECTOR_SIZE

        if verbose:
            print(f"  erase done — {done} bytes erased.          ")

    def write_binary(self, addr: int, data: bytes, verbose: bool = True):
        """Write binary blob at `addr` in page-sized chunks (no auto-erase)."""
        total  = len(data)
        offset = 0
        while offset < total:
            page_off = (addr + offset) % MAX_PAGE
            chunk    = min(MAX_PAGE - page_off, total - offset)
            self.write_page(addr + offset, data[offset:offset + chunk])
            offset += chunk
            if verbose:
                print(f"  write @ 0x{addr+offset-chunk:06X}  "
                      f"({offset*100//total:3d}%)", end="\r", flush=True)
        if verbose:
            print(f"  write done — {total} bytes written.         ")

    # -----------------------------------------------------------------------
    # Logo helpers
    # -----------------------------------------------------------------------
    @staticmethod
    def image_to_rgb565(path: str, width: int, height: int) -> bytes:
        """Convert image file to raw RGB565 little-endian bytes (width×height)."""
        if not HAS_PIL:
            raise RuntimeError("Pillow is not installed — run: pip install pillow")
        img = Image.open(path).convert("RGB")
        if img.size != (width, height):
            img = img.resize((width, height), Image.LANCZOS)
        pixels = img.load()
        buf = bytearray(width * height * 2)
        idx = 0
        for y in range(height):
            for x in range(width):
                r, g, b = pixels[x, y]
                rgb565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
                buf[idx]     = rgb565 & 0xFF
                buf[idx + 1] = (rgb565 >> 8) & 0xFF
                idx += 2
        return bytes(buf)

    @staticmethod
    def rgb565_to_image(data: bytes, width: int, height: int) -> "Image.Image":
        """Convert raw RGB565 little-endian bytes back to a PIL Image."""
        if not HAS_PIL:
            raise RuntimeError("Pillow is not installed — run: pip install pillow")
        img = Image.new("RGB", (width, height))
        pixels = img.load()
        idx = 0
        for y in range(height):
            for x in range(width):
                lo  = data[idx]
                hi  = data[idx + 1]
                idx += 2
                rgb565 = (hi << 8) | lo
                r = (rgb565 >> 8) & 0xF8
                g = (rgb565 >> 3) & 0xFC
                b = (rgb565 << 3) & 0xF8
                pixels[x, y] = (r, g, b)
        return img

    def read_sr1(self) -> int:
        """Read STATUS1 register (1 byte)."""
        _, data = self._send(CMD_READ_SR1, 0, b"")
        return data[0]

    def write_sr1(self, value: int):
        """Write STATUS1 register — clears write protection BP bits."""
        self._send(CMD_WRITE_SR1, 0, bytes([value & 0xFF]))

    def logo_upload(self, image_path: str, width: int, height: int,
                    verbose: bool = True):
        """Convert image and program it into the boot logo area."""
        total_bytes = width * height * 2
        logo_end    = FLASH_ADDR_LOGO + total_bytes
        if logo_end > FLASH_ADDR_FONT_DATA:
            raise ValueError(
                f"Logo {width}×{height} = {total_bytes} B would end at "
                f"0x{logo_end:06X}, past the logo area limit "
                f"0x{FLASH_ADDR_FONT_DATA:06X}. "
                f"Max logo size for this layout: "
                f"{FLASH_ADDR_FONT_DATA - FLASH_ADDR_LOGO} B "
                f"(e.g. 480×320).")
        if (width, height) != (LOGO_W, LOGO_H):
            print(f"WARNING: firmware draws the logo as {LOGO_W}×{LOGO_H} "
                  f"scanlines — a {width}×{height} image will look garbled.")
        if verbose:
            print(f"Converting {image_path} → {width}×{height} RGB565 "
                  f"({total_bytes} bytes)...")
        rgb565 = self.image_to_rgb565(image_path, width, height)
        if verbose:
            print(f"Erasing logo area @ 0x{FLASH_ADDR_LOGO:06X} ...")
        self.erase_range(FLASH_ADDR_LOGO, total_bytes, verbose=verbose)
        if verbose:
            print("Writing logo...")
        self.write_binary(FLASH_ADDR_LOGO, rgb565, verbose=verbose)
        if verbose:
            print("Logo upload complete.")

    def logo_download(self, output_path: str, width: int, height: int,
                      verbose: bool = True):
        """Read the boot logo area and save as PNG."""
        total_bytes = width * height * 2
        if verbose:
            print(f"Reading logo area @ 0x{FLASH_ADDR_LOGO:06X} "
                  f"({total_bytes} bytes)...")
        raw = self.read(FLASH_ADDR_LOGO, total_bytes)
        if verbose:
            print("Converting to image...")
        img = self.rgb565_to_image(raw, width, height)
        img.save(output_path)
        if verbose:
            print(f"Logo saved to {output_path}")

    def logo_erase(self, verbose: bool = True):
        """Erase the whole logo area — firmware then shows its built-in splash
        (it treats a first pixel of 0xFFFF as 'no logo')."""
        length = FLASH_ADDR_LOGO_END - FLASH_ADDR_LOGO
        if verbose:
            print(f"Erasing logo area 0x{FLASH_ADDR_LOGO:06X}-"
                  f"0x{FLASH_ADDR_LOGO_END - 1:06X} ({length} bytes)...")
        self.erase_range(FLASH_ADDR_LOGO, length, verbose=verbose)
        head = self.read(FLASH_ADDR_LOGO, MAX_PAGE)
        if any(b != 0xFF for b in head):
            raise RuntimeError("logo area not blank after erase — check "
                               "write protection (read-sr / write-sr 0x00)")
        if verbose:
            print("Logo erased — built-in splash on next power-up.")


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def parse_addr(s: str) -> int:
    return int(s, 0)


# ---------------------------------------------------------------------------
# CLI command handlers
# ---------------------------------------------------------------------------
def cmd_chip_id(tool: FlashTool, _args):
    jedec = tool.chip_id()
    mfr   = (jedec >> 16) & 0xFF
    dev   = jedec & 0xFFFF
    print(f"JEDEC ID: 0x{jedec:06X}  (MFR=0x{mfr:02X}, DEV=0x{dev:04X})")
    mfr_names = {0xEF: "Winbond", 0xC8: "GigaDevice", 0x20: "Micron/ST"}
    if mfr in mfr_names:
        print(f"Manufacturer: {mfr_names[mfr]}")


def cmd_read(tool: FlashTool, args):
    addr   = parse_addr(args.addr)
    length = int(args.length, 0)
    tool.check_range(addr, length)
    print(f"Reading {length} bytes @ 0x{addr:06X}...")
    data = tool.read(addr, length)
    if args.output:
        with open(args.output, "wb") as fh:
            fh.write(data)
        print(f"Saved to {args.output}")
    else:
        for i in range(0, len(data), 16):
            chunk    = data[i:i + 16]
            hex_part = " ".join(f"{b:02X}" for b in chunk)
            asc_part = "".join(chr(b) if 0x20 <= b < 0x7F else "." for b in chunk)
            print(f"  {addr+i:06X}:  {hex_part:<47}  {asc_part}")


def _guard_regions(addr: int, length: int, force: bool):
    hit = regions_touched(addr, length)
    if hit and not force:
        raise ValueError(
            f"0x{addr:06X}+{length} (sector-rounded) overlaps: {', '.join(hit)}. "
            f"Free space starts at 0x{FLASH_ADDR_FREE:06X}. "
            f"Re-run with --force if this is intended.")
    if hit:
        print(f"WARNING: overwriting {', '.join(hit)} (--force)")


def cmd_write(tool: FlashTool, args):
    addr = parse_addr(args.addr)
    with open(args.input, "rb") as fh:
        data = fh.read()
    tool.check_range(addr, len(data))
    _guard_regions(addr, len(data), args.force)
    print(f"Erasing {len(data)} bytes @ 0x{addr:06X}...")
    tool.erase_range(addr, len(data))
    print(f"Writing {len(data)} bytes...")
    tool.write_binary(addr, data)


def cmd_erase(tool: FlashTool, args):
    addr   = parse_addr(args.addr)
    length = int(args.length, 0)
    tool.check_range(addr, length)
    _guard_regions(addr, length, args.force)
    print(f"Erasing {length} bytes @ 0x{addr:06X}...")
    tool.erase_range(addr, length)


def cmd_read_sr1(tool: FlashTool, _args):
    sr = tool.read_sr1()
    busy = (sr >> 0) & 1
    wel  = (sr >> 1) & 1
    bp   = (sr >> 2) & 0x0F   # BP0-BP3
    tb   = (sr >> 5) & 1      # Top/Bottom (some chips: bit 5)
    srp  = (sr >> 7) & 1
    print(f"STATUS1 = 0x{sr:02X}  "
          f"(BUSY={busy} WEL={wel} BP[3:0]={bp:04b} SRP={srp})")
    if bp:
        print("  *** Write protection ACTIVE — run write-sr 0x00 to clear ***")
    else:
        print("  Write protection: none")


def cmd_write_sr1(tool: FlashTool, args):
    val = int(args.value, 0)
    print(f"Writing SR1 = 0x{val:02X} ...")
    tool.write_sr1(val)
    sr = tool.read_sr1()
    print(f"  SR1 after write: 0x{sr:02X}")


def cmd_logo_upload(tool: FlashTool, args):
    tool.logo_upload(args.image, args.width, args.height)


def cmd_logo_download(tool: FlashTool, args):
    tool.logo_download(args.output, args.width, args.height)


def cmd_logo_erase(tool: FlashTool, args):
    if args.backup:
        tool.logo_download(args.backup, LOGO_W, LOGO_H)
    tool.logo_erase()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(
        description="CSDR NOR flash tool (binary protocol over USB CDC)")
    parser.add_argument("port", help="Serial port (e.g. COM5 or /dev/ttyACM0)")

    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("chip-id", help="Read JEDEC chip ID")

    p_read = sub.add_parser("read", help="Read bytes from flash")
    p_read.add_argument("addr",   help="Start address (hex: 0x008000)")
    p_read.add_argument("length", help="Byte count (dec or hex)")
    p_read.add_argument("output", nargs="?",
                        help="Output file (default: hex dump to stdout)")

    p_write = sub.add_parser("write", help="Write binary file to flash (auto-erase)")
    p_write.add_argument("addr",  help="Start address")
    p_write.add_argument("input", help="Input binary file")
    p_write.add_argument("--force", action="store_true",
                         help="Allow overwriting a region the firmware uses")

    p_erase = sub.add_parser("erase", help="Erase flash range")
    p_erase.add_argument("addr",   help="Start address")
    p_erase.add_argument("length", help="Byte count")
    p_erase.add_argument("--force", action="store_true",
                         help="Allow erasing a region the firmware uses")

    p_lu = sub.add_parser("logo-upload", help="Upload boot logo image")
    p_lu.add_argument("image", help="Source image (PNG/JPG/BMP)")
    p_lu.add_argument("--width",  type=int, default=LOGO_W,
                      help=f"Logo width  in pixels (default {LOGO_W})")
    p_lu.add_argument("--height", type=int, default=LOGO_H,
                      help=f"Logo height in pixels (default {LOGO_H})")

    p_ld = sub.add_parser("logo-download", help="Download boot logo as PNG")
    p_ld.add_argument("output", help="Output PNG file")
    p_ld.add_argument("--width",  type=int, default=LOGO_W,
                      help=f"Logo width  in pixels (default {LOGO_W})")
    p_ld.add_argument("--height", type=int, default=LOGO_H,
                      help=f"Logo height in pixels (default {LOGO_H})")

    p_le = sub.add_parser("logo-erase",
                          help="Erase the boot logo (firmware shows built-in splash)")
    p_le.add_argument("--backup", metavar="PNG",
                      help="Save the current logo to this PNG before erasing")

    sub.add_parser("read-sr", help="Read STATUS1 register (shows write-protect bits)")

    p_wsr = sub.add_parser("write-sr", help="Write STATUS1 register (e.g. 0x00 to clear protection)")
    p_wsr.add_argument("value", help="New SR1 value (e.g. 0x00)")

    args = parser.parse_args()

    dispatch = {
        "chip-id":       cmd_chip_id,
        "read":          cmd_read,
        "write":         cmd_write,
        "erase":         cmd_erase,
        "read-sr":       cmd_read_sr1,
        "write-sr":      cmd_write_sr1,
        "logo-upload":   cmd_logo_upload,
        "logo-download": cmd_logo_download,
        "logo-erase":    cmd_logo_erase,
    }

    try:
        tool = FlashTool(args.port)
    except serial.SerialException as e:
        print(f"Cannot open {args.port}: {e}", file=sys.stderr)
        sys.exit(1)

    try:
        dispatch[args.command](tool, args)
    except FlashProtoError as e:
        print(f"Protocol error: {e}", file=sys.stderr)
        sys.exit(1)
    except (ValueError, RuntimeError, FileNotFoundError) as e:
        print(f"Error: {e}", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted.")
        sys.exit(1)
    finally:
        tool.close()


if __name__ == "__main__":
    main()
