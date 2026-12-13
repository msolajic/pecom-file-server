#!/usr/bin/env python3
"""
Ei Pecom 64 RS-232 Fajl Server (4800 bps)
Autor: Gemini (uz hardversko testiranje na realnom Pecomu 64)

Podrzane mrezne komande iz Pecom 64 ROM-a (RU170887 / v4.0):
  - BASIC:   WRITE, DWRITE, PGREAD, DREAD, MSG, SEND, LOGIN, LOGOUT, LPRINT, LLIST
  - Editor:  WRITE, BWRITE, READ, DIR, DIR *, DIR <0-15>, DEL, REN, COPY,
             DLOCK, DUNLOCK, RLOCK, RUNLOCK, PLOCK, PUNLOCK, PRINT
  - Monitor: WRITE, READ

Hardverska napomena:
  - Pecom TX -> PC DB-9 Pin 2 (RX) direktno (-3 V / +10.5 V, RS-232 polaritet)
  - PC DB-9 Pin 3 (TX) -> NPN invertor (BC547 + 10k + 4.7k + 1N4148) -> Pecom RX (/EF2)
  - Pecom GND -> PC DB-9 Pin 5 (GND)
"""

import argparse
import json
import os
import shutil
import time
import serial

# Fiksne duzine zaglavlja (od opkoda do zakljucno sa EOT=0x04, bez XOR bajta)
FIXED_HEADER_LEN = {
    0x80: 14,  # WRITE / DWRITE / BWRITE
    0x81: 12,  # PGREAD / DREAD / READ
    0x82: 13,  # PGREAD / DREAD / READ sa kanalom (0-15)
    0x84: 11,  # DEL
    0x85: 20,  # REN
    0x86: 20,  # COPY
    0x87: 21,  # COPY sa izvornim kanalom (0-15)
    0x88: 13,  # SEND
    0x89: 5,   # DSPY
    0x8A: 5,   # DIR
    0x8B: 5,   # DIR * / DIR <kanal>
    0x8C: 4,   # PLOCK
    0x8D: 4,   # PUNLOCK
    0x8E: 4,   # PRINT / LPRINT / LLIST
    0x8F: 4,   # RLOCK
    0x90: 11,  # DLOCK
    0x91: 4,   # RUNLOCK
    0x92: 11,  # DUNLOCK
}

MODE_NAMES = {
    0x01: "BASIC",
    0x81: "DATA",
    0x02: "MON",
    0x03: "EDIT",
}


def xor_bytes(data: bytes) -> int:
    """Racuna 8-bitnu XOR kontrolnu sumu koju koristi Pecom 64 protokol."""
    x = 0
    for b in data:
        x ^= b
    return x


def split_pecom_name(raw9: bytes) -> tuple[str, str]:
    """Izdvaja (ime, ekstenzija) iz 9-bajtnog Pecom polja (6 + 3 znaka)."""
    name = raw9[:6].decode("ascii", errors="replace").strip().upper()
    ext = raw9[6:9].decode("ascii", errors="replace").strip().upper()
    name = name.replace("/", "").replace("\\", "")
    ext = ext.replace("/", "").replace("\\", "")
    return name, ext


def parse_pecom_name(raw9: bytes) -> str:
    """Pretvara 9-bajtni Pecom naziv u standardno IME.EXT."""
    name, ext = split_pecom_name(raw9)
    return f"{name}.{ext}" if ext else name


def split_disk_name(entry: str) -> tuple[str, str]:
    """Razdvaja ime fajla sa diska na (ime, ekstenzija) u velikim slovima."""
    up = entry.upper()
    if "." in up:
        stem, ext = up.rsplit(".", 1)
        return stem, ext
    return up, ""


def format_dir_name(entry: str) -> str:
    """Poravnava naziv fajla za 40-kolonski prikaz u Pecom Editoru."""
    stem, ext = split_disk_name(entry)
    return f"{stem:<6}.{ext:<3}" if ext else f"{stem:<10}"


def match_pecom_wildcard(entry: str, raw9: bytes) -> bool:
    """Proverava podudaranje fajla sa Pecom sablonom (podrzava dzoker '*')."""
    pat_name, pat_ext = split_pecom_name(raw9)
    stem, ext = split_disk_name(entry)
    return (pat_name == "*" or stem == pat_name) and (pat_ext == "*" or ext == pat_ext)


class PecomServer:
    def __init__(
        self,
        port: str,
        baud: int,
        root_dir: str,
        rx_parity: str,
        tx_mode: str,
        print_log: str | None = None,
    ):
        self.root_dir = root_dir
        self.tx_mode = tx_mode
        self.baud = baud
        self.print_log = print_log
        self.logged_in = False
        self.msg_enabled = True
        self.rx_parity = serial.PARITY_SPACE if rx_parity == "space" else serial.PARITY_NONE
        os.makedirs(self.root_dir, exist_ok=True)

        self.locks_path = os.path.join(self.root_dir, ".pecom_locks.json")
        self.locks = self._load_locks()

        self.ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=self.rx_parity,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.5,
        )
        self.ser.break_condition = False

    # --- Fajl sistem i zakljucavanje ---

    def _load_locks(self) -> dict:
        default = {"dlock": [], "rlock": False, "plock": False}
        if not os.path.isfile(self.locks_path):
            return default
        try:
            with open(self.locks_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            return {
                "dlock": sorted({str(x).upper() for x in data.get("dlock", [])}),
                "rlock": bool(data.get("rlock", False)),
                "plock": bool(data.get("plock", False)),
            }
        except (OSError, ValueError):
            return default

    def _save_locks(self):
        try:
            with open(self.locks_path, "w", encoding="utf-8") as f:
                json.dump(self.locks, f, indent=2)
        except OSError as exc:
            print(f"[!] Greska pri cuvanju zakljucavanja: {exc}")

    def is_dlocked(self, filename: str) -> bool:
        return filename.upper() in self.locks["dlock"]

    def list_dir_files(self, directory: str) -> list[str]:
        if not os.path.isdir(directory):
            return []
        return [
            e for e in sorted(os.listdir(directory), key=str.upper)
            if not e.startswith(".") and os.path.isfile(os.path.join(directory, e))
        ]

    def channel_dir(self, channel: int | None) -> str:
        """Za kanale 0-15 koristi podfolder root_dir/<kanal> ako postoji."""
        if channel is not None:
            sub = os.path.join(self.root_dir, str(channel))
            if os.path.isdir(sub):
                return sub
        return self.root_dir

    def resolve_file(self, filename: str, channel: int | None = None) -> str | None:
        search_dir = self.channel_dir(channel)
        target = filename.upper()
        for entry in self.list_dir_files(search_dir):
            if entry.upper() == target:
                return os.path.join(search_dir, entry)
        return None

    # --- Niskonivovski RS-232 sloj ---

    def set_rx_mode(self):
        """Pecom TX salje 8 data + 1 SPACE bit + pauza -> 8S1 na PC strani."""
        self.ser.parity = self.rx_parity
        self.ser.stopbits = serial.STOPBITS_ONE

    def set_tx_mode(self):
        """Slanje ka Pecomu koristi 8N2 uz 0x00 razdelnik ili BREAK impuls."""
        self.ser.parity = serial.PARITY_NONE
        self.ser.stopbits = serial.STOPBITS_TWO

    def read_exact(self, n: int, timeout_s: float = 5.0) -> bytes | None:
        buf = bytearray()
        deadline = time.monotonic() + timeout_s
        while len(buf) < n:
            chunk = self.ser.read(n - len(buf))
            if chunk:
                buf.extend(chunk)
                deadline = time.monotonic() + timeout_s
            elif time.monotonic() > deadline:
                return None
        return bytes(buf)

    def send_to_pecom(
        self,
        data: bytes,
        hold_break_after: bool = False,
        keep_tx_mode: bool = False,
        break_hold_s: float = 0.005,
    ):
        """
        Salje bajtove ka Pecomovoj prijemnoj rutini (0xE719):
        - 'zero': iza svakog bajta ubacuje 0x00 (obezbedjuje SPACE/BN2 posle stop-bita).
        - 'break': posle svakog bajta generise kratak BREAK impuls.
        Kod hold_break_after=True, BREAK pauzira Pecom na 0xE6D7 dok se UART vrati u RX.
        """
        byte_wire_s = 11.2 / self.baud
        self.set_tx_mode()

        if self.tx_mode == "zero":
            if hold_break_after and len(data) > 0:
                wire = bytearray()
                for b in data[:-1]:
                    wire.append(b)
                    wire.append(0x00)
                wire.append(data[-1])

                t0 = time.monotonic()
                self.ser.write(wire)
                self.ser.flush()
                wait_s = (t0 + len(wire) * byte_wire_s + 0.008) - time.monotonic()
                if wait_s > 0:
                    time.sleep(wait_s)

                self.ser.break_condition = True
                time.sleep(break_hold_s)
                self.ser.reset_input_buffer()
                self.set_rx_mode()
                self.ser.break_condition = False
                return

            wire = bytearray()
            for b in data:
                wire.append(b)
                wire.append(0x00)

            t0 = time.monotonic()
            sent = 0
            for i in range(0, len(wire), 32):
                chunk = wire[i : i + 32]
                self.ser.write(chunk)
                self.ser.flush()
                sent += len(chunk)
                rem = (t0 + sent * byte_wire_s) - time.monotonic()
                if rem > 0.002:
                    time.sleep(rem - 0.002)

            rem = (t0 + sent * byte_wire_s + 0.015) - time.monotonic()
            if rem > 0:
                time.sleep(rem)
            if not keep_tx_mode:
                self.set_rx_mode()
                self.ser.reset_input_buffer()
        else:
            last_idx = len(data) - 1
            for idx, b in enumerate(data):
                self.ser.write(bytes([b]))
                self.ser.flush()
                time.sleep(byte_wire_s + 0.003)

                self.ser.break_condition = True
                is_last_hold = hold_break_after and idx == last_idx
                time.sleep(break_hold_s if is_last_hold else 0.004)

                if is_last_hold:
                    self.ser.reset_input_buffer()
                    self.set_rx_mode()
                    self.ser.break_condition = False
                    return

                self.ser.break_condition = False
                time.sleep(0.002)

            time.sleep(0.005)
            if not keep_tx_mode:
                self.set_rx_mode()
                self.ser.reset_input_buffer()

    def send_data_block(self, data: bytes, pre_data_delay: float = 0.02):
        """
        Standardan odgovor za PGREAD / DREAD / READ / DIR:
        1) ACK1 + ACK2 + len_hi + len_lo
        2) Pauza dok Pecom pripremi memoriju (u Editoru popunjavanje razmacima)
        3) ACK3 (0x00) + podaci + XOR
        """
        total_len = len(data) + 1
        prefix = bytes([0x00, 0x00, (total_len >> 8) & 0xFF, total_len & 0xFF])
        body = bytearray([0x00])
        body.extend(data)
        body.append(xor_bytes(data))

        self.send_to_pecom(prefix, keep_tx_mode=True)
        if pre_data_delay > 0:
            time.sleep(pre_data_delay)
        self.send_to_pecom(bytes(body))

    def recv_header(self) -> tuple[bytes, bool] | None:
        """Prima zaglavlje prema tacnoj duzini opkoda iz ROM-a ili 0x04 LOGIN prozivku."""
        first = self.ser.read(1)
        if not first:
            return None

        op = first[0]
        if op == 0x04:
            return b"\x04", True
        # Ignorisi 0x00 od SEQ/REQ rukovanja i sum van opsega opkoda (0x80..0x92)
        if op < 0x80 or op > 0x92:
            return None

        if op in FIXED_HEADER_LEN:
            rest = self.read_exact(FIXED_HEADER_LEN[op], timeout_s=2.0)
            if rest is None:
                print(f"[!] Timeout u zaglavlju za opkod 0x{op:02X}")
                return None
            hdr = bytes([op]) + rest[:-1]
            xor_rx = rest[-1]
        else:
            # Opkod 0x83 (MSG): promenljiva duzina do 0x04 + XOR
            buf = bytearray([op])
            deadline = time.monotonic() + 2.5
            while True:
                b = self.ser.read(1)
                if not b:
                    if time.monotonic() > deadline:
                        print(f"[!] Timeout u MSG zaglavlju: {buf.hex(' ').upper()}")
                        return None
                    continue
                buf.append(b[0])
                deadline = time.monotonic() + 2.5
                if b[0] == 0x04 and len(buf) >= 3:
                    break
                if len(buf) > 160:
                    return None
            xor_b = self.read_exact(1, timeout_s=1.0)
            if xor_b is None:
                return None
            hdr = bytes(buf)
            xor_rx = xor_b[0]

        calc = xor_bytes(hdr)
        ok = (calc == xor_rx) and (hdr[-1] == 0x04)
        print(
            f"[RX HDR] {hdr.hex(' ').upper()} | XOR={xor_rx:02X} "
            f"({'OK' if ok else f'GRESKA, ocekivano {calc:02X}'})"
        )
        return hdr, ok

    # --- Obrada komandi ---

    def handle_login_poll(self):
        """Odgovara na pozadinsku LOGIN prozivku (0x8E27) i daje 40 ms prozor za tastaturu."""
        if not self.logged_in:
            self.logged_in = True
            print("[LOGIN] Pecom prijavljen (LPRINT/LLIST/PRINT preusmereni na server)")
        self.send_to_pecom(b"\x04", hold_break_after=True, break_hold_s=0.04)

    def handle_write(self, hdr: bytes):
        total_len = (hdr[1] << 8) | hdr[2]
        filename = parse_pecom_name(hdr[3:12])
        mode_str = MODE_NAMES.get(hdr[12], f"0x{hdr[12]:02X}")
        print(f"    -> WRITE/{mode_str} '{filename}' ({total_len} B)")

        if not filename or self.is_dlocked(filename):
            print(f"    -> Odbijeno (DLOCK ili neispravno ime)")
            self.send_to_pecom(b"\x00\x01")
            return

        self.send_to_pecom(b"\x00\x00", hold_break_after=True)
        raw = self.read_exact(total_len + 1, timeout_s=30.0)
        if raw is None:
            print("[!] Timeout pri prijemu podataka!")
            return

        payload, xor_rx = raw[:-1], raw[-1]
        if xor_bytes(payload) != xor_rx:
            print(f"[!] XOR greska u podacima (primljeno={xor_rx:02X})")
            self.send_to_pecom(b"\x01")
            return

        file_data = payload[1:]  # Preskace vodeci mode_flag bajt
        existing = self.resolve_file(filename)
        out_path = existing if existing else os.path.join(self.root_dir, filename)
        with open(out_path, "wb") as f:
            f.write(file_data)

        print(f"    -> Sacuvano {len(file_data)} B u '{out_path}' (XOR OK)")
        self.send_to_pecom(b"\x00\x00")

    def handle_read(self, hdr: bytes):
        if hdr[0] == 0x82:
            channel, filename, mode_flag = hdr[1], parse_pecom_name(hdr[2:11]), hdr[11]
        else:
            channel, filename, mode_flag = None, parse_pecom_name(hdr[1:10]), hdr[10]

        mode_str = MODE_NAMES.get(mode_flag, f"0x{mode_flag:02X}")
        ch_info = f" [ch={channel}]" if channel is not None else ""
        file_path = self.resolve_file(filename, channel=channel)

        if not file_path:
            print(f"    -> READ/{mode_str}{ch_info} '{filename}' -> NIJE PRONADJEN")
            self.send_to_pecom(b"\x00\x01")
            return

        with open(file_path, "rb") as f:
            data = f.read()
        if not data:
            self.send_to_pecom(b"\x00\x01")
            return

        print(f"    -> READ/{mode_str}{ch_info} '{filename}' ({len(data)} B)")
        delay = (0.35 + len(data) * 0.00008) if mode_flag == 0x03 else 0.02
        t0 = time.monotonic()
        self.send_data_block(data, pre_data_delay=delay)
        print(f"    -> Poslato za {time.monotonic() - t0:.2f} s.")

    def handle_dir(self, hdr: bytes):
        lines: list[str] = []

        if hdr[0] == 0x8A:
            files = self.list_dir_files(self.root_dir)
            print(f"    -> DIR ({len(files)} fajlova)")
            for entry in files:
                size = os.path.getsize(os.path.join(self.root_dir, entry))
                mark = " *" if self.is_dlocked(entry) else ""
                lines.append(f"{format_dir_name(entry)} {size:6d}{mark}")
            if not lines:
                lines.append("(PRAZAN DIREKTORIJUM)")
        elif hdr[1] == 0x2A:  # DIR *
            print("    -> DIR * (glavni + kanali)")
            for entry in self.list_dir_files(self.root_dir):
                size = os.path.getsize(os.path.join(self.root_dir, entry))
                mark = " *" if self.is_dlocked(entry) else ""
                lines.append(f"{format_dir_name(entry)} {size:6d}{mark}")
            for ch in range(16):
                sub = os.path.join(self.root_dir, str(ch))
                if os.path.isdir(sub):
                    sub_files = self.list_dir_files(sub)
                    lines.append(f"--- KANAL {ch} ({len(sub_files)}) ---")
                    for entry in sub_files:
                        size = os.path.getsize(os.path.join(sub, entry))
                        lines.append(f"{format_dir_name(entry)} {size:6d}")
            if not lines:
                lines.append("(PRAZAN DIREKTORIJUM)")
        else:  # DIR <kanal 0-15>
            ch = hdr[1]
            sub = os.path.join(self.root_dir, str(ch))
            print(f"    -> DIR {ch}")
            if os.path.isdir(sub):
                for entry in self.list_dir_files(sub):
                    size = os.path.getsize(os.path.join(sub, entry))
                    lines.append(f"{format_dir_name(entry)} {size:6d}")
                if not lines:
                    lines.append(f"KANAL {ch}: (PRAZNO)")
            else:
                lines.append(f"KANAL {ch}: (NEMA FOLDERA)")

        text_bytes = ("\r".join(lines) + "\r").encode("ascii", errors="replace")
        delay = 0.35 + len(text_bytes) * 0.00008
        t0 = time.monotonic()
        self.send_data_block(text_bytes, pre_data_delay=delay)
        print(f"    -> DIR poslat ({len(lines)} redova) za {time.monotonic() - t0:.2f} s.")

    def handle_del(self, hdr: bytes):
        raw9 = hdr[1:10]
        matched = [e for e in self.list_dir_files(self.root_dir) if match_pecom_wildcard(e, raw9)]
        if not matched:
            self.send_to_pecom(b"\x00\x01")
            return

        deleted, blocked = [], []
        for entry in matched:
            if self.is_dlocked(entry):
                blocked.append(entry)
                continue
            try:
                os.remove(os.path.join(self.root_dir, entry))
                deleted.append(entry)
            except OSError:
                blocked.append(entry)

        print(f"    -> DEL '{parse_pecom_name(raw9)}': obrisano={len(deleted)}, odbijeno={len(blocked)}")
        self.send_to_pecom(b"\x00\x00" if (deleted and not blocked) else b"\x00\x01")

    def handle_ren(self, hdr: bytes):
        old_name, new_name = parse_pecom_name(hdr[1:10]), parse_pecom_name(hdr[10:19])
        src_path = self.resolve_file(old_name)
        dst_existing = self.resolve_file(new_name)

        if (
            not src_path
            or not new_name
            or self.is_dlocked(old_name)
            or self.is_dlocked(new_name)
            or (dst_existing and os.path.abspath(dst_existing) != os.path.abspath(src_path))
        ):
            print(f"    -> REN '{old_name}' -> '{new_name}' (odbijeno)")
            self.send_to_pecom(b"\x00\x01")
            return

        os.rename(src_path, os.path.join(self.root_dir, new_name))
        print(f"    -> REN '{old_name}' -> '{new_name}' (OK)")
        self.send_to_pecom(b"\x00\x00")

    def handle_copy(self, hdr: bytes):
        if hdr[0] == 0x87:
            channel, src_name, dst_name = hdr[1], parse_pecom_name(hdr[2:11]), parse_pecom_name(hdr[11:20])
        else:
            channel, src_name, dst_name = None, parse_pecom_name(hdr[1:10]), parse_pecom_name(hdr[10:19])

        src_path = self.resolve_file(src_name, channel=channel)
        if not src_path or not dst_name or self.is_dlocked(dst_name):
            self.send_to_pecom(b"\x00\x01")
            return

        dst_existing = self.resolve_file(dst_name)
        dst_path = dst_existing if dst_existing else os.path.join(self.root_dir, dst_name)
        if os.path.abspath(src_path) == os.path.abspath(dst_path):
            self.send_to_pecom(b"\x00\x01")
            return

        shutil.copyfile(src_path, dst_path)
        print(f"    -> COPY '{src_name}' -> '{dst_name}' (OK)")
        self.send_to_pecom(b"\x00\x00")

    def handle_dlock(self, hdr: bytes, lock: bool):
        raw9 = hdr[1:10]
        matched = [e for e in self.list_dir_files(self.root_dir) if match_pecom_wildcard(e, raw9)]
        if not matched:
            self.send_to_pecom(b"\x00\x01")
            return

        dset = set(self.locks["dlock"])
        for entry in matched:
            dset.add(entry.upper()) if lock else dset.discard(entry.upper())
        self.locks["dlock"] = sorted(dset)
        self._save_locks()
        print(f"    -> {'DLOCK' if lock else 'DUNLOCK'} {', '.join(matched)}")
        self.send_to_pecom(b"\x00\x00")

    def handle_global_lock(self, op: int):
        mapping = {
            0x8F: ("rlock", True, "RLOCK"),
            0x91: ("rlock", False, "RUNLOCK"),
            0x8C: ("plock", True, "PLOCK"),
            0x8D: ("plock", False, "PUNLOCK"),
        }
        key, val, label = mapping[op]
        self.locks[key] = val
        self._save_locks()
        print(f"    -> {label} (OK)")
        self.send_to_pecom(b"\x00\x00")

    def handle_msg(self, hdr: bytes):
        arg = hdr[1]
        if arg == 0xFF:
            self.msg_enabled = False
            print("    -> MSG ZABRANA (poruke izmedju stanica iskljucene)")
            self.send_to_pecom(b"\x00\x00")
            return
        if arg == 0x80:
            self.msg_enabled = True
            print("    -> MSG DOZVOLA (poruke izmedju stanica ukljucene)")
            self.send_to_pecom(b"\x00\x00")
            return

        text = hdr[2:-1].decode("ascii", errors="replace")
        if not self.msg_enabled:
            print(f"    -> MSG za STANICU {arg} ODBIJENO (zabrana): \"{text}\"")
            self.send_to_pecom(b"\x00\x01")
            return

        print(f"    -> MSG za STANICU {arg}: \"{text}\"")
        self.send_to_pecom(b"\x00\x00")

    def handle_send(self, hdr: bytes):
        dest = "*" if hdr[1] == 0x2A else str(hdr[1])
        filename = parse_pecom_name(hdr[2:11])
        print(f"    -> SEND '{filename}' ka stanici {dest} (zabelezeno)")
        self.send_to_pecom(b"\x00\x00")

    def handle_print(self):
        print("    -> PRINT/LPRINT/LLIST...")
        self.send_to_pecom(b"\x00\x00", hold_break_after=True)

        buf = bytearray()
        deadline = time.monotonic() + 5.0
        while True:
            b = self.ser.read(1)
            if not b:
                if time.monotonic() > deadline:
                    break
                continue
            if b[0] == 0x04:
                break
            buf.append(b[0])
            deadline = time.monotonic() + 3.0

        text = buf.decode("ascii", errors="replace").replace("\r\n", "\n").replace("\r", "\n")
        print("--- STAMPA POCETAK ---\n" + text + ("" if text.endswith("\n") else "\n") + "--- STAMPA KRAJ ---")
        if self.print_log:
            with open(self.print_log, "a", encoding="utf-8") as f:
                f.write(text + ("" if text.endswith("\n") else "\n"))

    # --- Glavna petlja ---

    def run_monitor(self):
        print(f"[MONITOR] Slusam na {self.ser.port} @ {self.ser.baudrate} bps (Ctrl+C za izlaz)...")
        try:
            while True:
                data = self.ser.read(64)
                if data:
                    hx = data.hex(" ").upper()
                    asc = "".join(chr(b) if 32 <= b <= 126 else "." for b in data)
                    print(f"RX ({len(data):2d} B): {hx:<48} | {asc}")
        except KeyboardInterrupt:
            print("\nZaustavljeno.")

    def run(self):
        print(f"Pecom 64 fajl server: {self.ser.port} @ {self.ser.baudrate} bps")
        print(f"Direktorijum: {os.path.abspath(self.root_dir)} | TX mode: {self.tx_mode}\n")

        try:
            while True:
                res = self.recv_header()
                if res is None:
                    continue
                hdr, ok = res
                if not ok:
                    self.send_to_pecom(b"\x01")
                    continue

                op = hdr[0]
                if op == 0x04:
                    self.handle_login_poll()
                elif op == 0x80:
                    self.handle_write(hdr)
                elif op in (0x81, 0x82):
                    self.handle_read(hdr)
                elif op in (0x8A, 0x8B):
                    self.handle_dir(hdr)
                elif op == 0x84:
                    self.handle_del(hdr)
                elif op == 0x85:
                    self.handle_ren(hdr)
                elif op in (0x86, 0x87):
                    self.handle_copy(hdr)
                elif op == 0x90:
                    self.handle_dlock(hdr, lock=True)
                elif op == 0x92:
                    self.handle_dlock(hdr, lock=False)
                elif op in (0x8C, 0x8D, 0x8F, 0x91):
                    self.handle_global_lock(op)
                elif op == 0x83:
                    self.handle_msg(hdr)
                elif op == 0x88:
                    self.handle_send(hdr)
                elif op == 0x8E:
                    self.handle_print()
                elif op == 0x89:
                    print("    -> DSPY (nije podrzano, saljem ERR 88)")
                    self.send_to_pecom(b"\x00\x01")
                else:
                    self.send_to_pecom(b"\x00\x01")
        except KeyboardInterrupt:
            print("\nServer zaustavljen.")
        finally:
            self.ser.close()


def main():
    p = argparse.ArgumentParser(description="Fajl server za Ei Pecom 64 (4800 bps)")
    p.add_argument("port", help="Serijski port (npr. COM4 ili /dev/ttyUSB0)")
    p.add_argument("-b", "--baud", type=int, default=4800, help="Brzina u bps (podrazumevano 4800)")
    p.add_argument("-d", "--dir", default="pecom_files", help="Direktorijum za fajlove")
    p.add_argument("--rx-parity", choices=["space", "none"], default="space", help="Paritet prijema (8S1 / 8N1)")
    p.add_argument("--tx-mode", choices=["zero", "break"], default="zero", help="Nacin generisanja SPACE impulsa")
    p.add_argument("--print-log", default=None, help="Fajl za cuvanje LPRINT/LLIST/PRINT izlaza")
    p.add_argument("--monitor", action="store_true", help="Pasivni prikaz sirovih bajtova")
    args = p.parse_args()

    srv = PecomServer(args.port, args.baud, args.dir, args.rx_parity, args.tx_mode, args.print_log)
    srv.run_monitor() if args.monitor else srv.run()


if __name__ == "__main__":
    main()