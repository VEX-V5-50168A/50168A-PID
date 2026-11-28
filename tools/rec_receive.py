#!/usr/bin/env python3
"""Receive a recorded driver run from the Brain over the USB cable (for when there is no SD card).

    python3 tools/rec_receive.py
    python3 tools/rec_receive.py --watch

1. Plug the USB cable straight into the Brain (not the controller) while the program keeps running.
   Do not stop the program: the run is only in the Brain's memory.
2. Start this script, then hold Up for 0.6 seconds and release. Older hold-to-aim firmware uses a tap
   to send. Progress shows on the controller screen.
3. After all rows and the whole-file SHA-256 match, the run is written, flushed and read back for verification.
   The receiver saves recordings/rec_NNN.csv and returns a confirmation to hash-enabled firmware.
   If rows were damaged, the script says how many are missing; hold Up and release again and it fills them in.

Only the Python standard library is needed. The serial port must not be open in another program:
close the VS Code / VEXcode terminal for this robot first.

To recover a run from text copied out of a terminal instead:

    python3 tools/rec_receive.py --from-file terminal.txt
"""
import argparse
import binascii
import errno
import fcntl
import glob
import hashlib
import os
import re
import select
import subprocess
import sys
import tempfile
import termios
import time
from pathlib import Path

# The body may not contain '#': a frame cut off by lost bytes must not run on into the next frame.
LINE = re.compile(r"#([BRE] [^#*\r\n]*)\*([0-9A-F]{4})")


class Collector:
    """Collect framed rows and verify a whole-file hash when the firmware declares one."""

    def __init__(self):
        self.runs = {}     # run id -> {"columns": str | None, "rows": int | None, "data": {row: csv}}
        self.damaged = 0
        self.current = None
        self.finished = set()

    def feed(self, text):
        """Feed one line of text. Returns the run id when that run just became complete, else None."""
        # If lost bytes glued a cut-off frame to a whole one, the whole one is the last match.
        matches = list(LINE.finditer(text))
        match = matches[-1] if matches else None
        if not match:
            if text.lstrip().startswith("#"):
                self.damaged += 1
            return None
        body, crc = match.group(1), int(match.group(2), 16)
        if binascii.crc_hqx(body.encode("ascii", "replace"), 0xFFFF) != crc:
            self.damaged += 1
            return None
        kind, _, rest = body.partition(" ")
        parts = rest.split(" ", 2)
        try:
            run = parts[0]
            info = self.runs.setdefault(run, {"columns": None, "rows": None, "data": {},
                                              "requires_hash": False, "expected_hash": None})
            self.current = run
            if kind == "B":
                rows, columns = int(parts[1]), parts[2]
                requires_hash = columns.startswith("SHA256 ")
                if requires_hash:
                    columns = columns[len("SHA256 "):]
                if rows < 0:
                    raise ValueError("negative row count")
                if run in self.finished:
                    # A repeated send may follow a Brain restart with a reused uptime-based id.
                    # Read the complete transmission before deciding whether it was saved already.
                    info["data"] = {}
                    self.finished.discard(run)
                elif (info["rows"] not in (None, rows) or info["columns"] not in (None, columns) or
                      (info["columns"] is not None and info["requires_hash"] != requires_hash)):
                    # Same id but a different run: never fill one run's gaps with another's rows.
                    print(f"Run {run} started over with different contents; discarding what came before.")
                    info["data"] = {}
                info["rows"], info["columns"] = rows, columns
                info["requires_hash"], info["expected_hash"] = requires_hash, None
            elif kind == "R":
                index = int(parts[1])
                if index < 0 or (info["rows"] is not None and index >= info["rows"]):
                    raise ValueError("row outside recording")
                info["data"][index] = parts[2]
            elif kind == "E":
                rows = int(parts[1])
                if rows < 0 or info["rows"] not in (None, rows):
                    raise ValueError("end row count differs")
                if len(parts) == 3:
                    if not re.fullmatch(r"[0-9a-f]{64}", parts[2]):
                        raise ValueError("invalid SHA-256")
                    info["requires_hash"], info["expected_hash"] = True, parts[2]
                info["rows"] = rows
        except (IndexError, ValueError):
            self.damaged += 1
            return None
        # A resend can fill the last gap with any row, so check after every line, not only at the end line.
        if self.complete(run) and run not in self.finished:
            self.finished.add(run)
            return run
        return None

    def missing(self, run):
        info = self.runs[run]
        if info["rows"] is None:
            return None
        return [i for i in range(info["rows"]) if i not in info["data"]]

    def complete(self, run):
        info = self.runs.get(run)
        if not info or info["columns"] is None or self.missing(run) != []:
            return False
        if info["requires_hash"]:
            return info["expected_hash"] == hashlib.sha256(self.csv_text(run).encode("ascii")).hexdigest()
        return True

    def csv_text(self, run):
        info = self.runs[run]
        rows = [info["data"][i] for i in range(info["rows"])]
        return info["columns"] + "\n" + "".join(row + "\n" for row in rows)


def save(collector, run, directory):
    directory.mkdir(parents=True, exist_ok=True)
    data = collector.csv_text(run).encode("ascii")
    digest = hashlib.sha256(data).hexdigest()
    expected = collector.runs[run]["expected_hash"]
    if expected and digest != expected:
        raise ValueError("Recording SHA-256 does not match the Brain")
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(prefix=".rec_", suffix=".tmp", dir=directory, delete=False) as handle:
            temporary = Path(handle.name)
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        if hashlib.sha256(temporary.read_bytes()).hexdigest() != digest:
            raise OSError("Saved CSV failed SHA-256 readback verification")
        for number in range(1, 1000):
            path = directory / f"rec_{number:03d}.csv"
            try:
                os.link(temporary, path)  # Publish the complete file without replacing another run.
            except FileExistsError:
                continue
            return path
        raise OSError(f"{directory}: rec_001 to rec_999 are all taken")
    finally:
        if temporary:
            temporary.unlink(missing_ok=True)


def report(collector, run, directory):
    path = save(collector, run, directory)
    rows = collector.runs[run]["rows"]
    print(f"Saved {path} ({rows} rows, run {run}).")
    print(f"SHA256 {hashlib.sha256(path.read_bytes()).hexdigest()}")
    print(f"Next: python3 tools/rec_to_auton.py {path} --install")
    return path


def confirm_saved(fd, run, rows, digest):
    body = f"A {run} {rows} {digest}".encode("ascii")
    data = b"#" + body + f"*{binascii.crc_hqx(body, 0xFFFF):04X}\n".encode("ascii")
    deadline = time.monotonic() + 1
    while data:
        try:
            written = os.write(fd, data)
            if written == 0:
                raise OSError("USB closed while confirming the saved file")
            data = data[written:]
        except BlockingIOError:
            if time.monotonic() >= deadline:
                raise OSError("USB confirmation timed out")
            select.select([], [fd], [], 0.05)


def brain_ports():
    if sys.platform == "darwin":
        # Match the Brain USB ids and the user-port suffix used by the VEX extension on Mac.
        # A background receiver must leave the programming port available to VEXcode.
        result = subprocess.run(
            ["/usr/sbin/ioreg", "-r", "-c", "IOUSBHostInterface", "-l", "-w", "0"],
            capture_output=True, text=True, timeout=3, check=True,
        )
        ports = []
        for interface in re.split(r"(?m)(?=^\+-o )", result.stdout):
            if not (re.search(r'"idVendor"\s*=\s*10376\b', interface) and
                    re.search(r'"idProduct"\s*=\s*1281\b', interface)):
                continue
            for path in re.findall(r'"IOCalloutDevice"\s*=\s*"(/dev/cu\.usbmodem[^"\r\n]+)"', interface):
                if path.endswith("3"):
                    ports.append(path)
        return sorted(set(ports))
    return sorted(glob.glob("/dev/cu.usbmodem*"))


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)  # One receiver owns this port and returns the save confirmation.
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0                                    # Input flags: no translation.
        attrs[1] = 0                                    # Output flags.
        attrs[2] |= termios.CREAD | termios.CLOCAL      # Enable reading, ignore modem lines.
        attrs[3] = 0                                    # Local flags: raw, no echo.
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)
    except BaseException:
        os.close(fd)
        raise
    return fd


def listen(directory, timeout_s, ports=None, watch=False):
    fixed = bool(ports)  # Ports named with --port are not re-scanned.
    ports = ports or brain_ports()
    if not ports and not watch:
        sys.exit("No Brain found. Plug the USB cable into the Brain (not the controller) and try again.")
    fds, busy = {}, set()

    def try_open(path):
        try:
            fds[open_port(path)] = path
            busy.discard(path)
            return True
        except OSError as error:
            if path not in busy:  # Say it once, not on every re-scan.
                if error.errno == errno.EBUSY:
                    print(f"{path} is in use: close the VS Code / VEXcode terminal for this robot.")
                else:
                    print(f"{path}: {error.strerror}")
            busy.add(path)
            return False

    for path in ports:
        try_open(path)
    if not fds and not watch:
        sys.exit("Could not open any Brain port.")
    if fds:
        print(f"Listening on {', '.join(fds.values())}. Hold Up for 0.6 seconds and release. Ctrl+C to quit.")
    else:
        print("Waiting for a Brain USB connection. Hold Up for 0.6 seconds and release after connecting.")

    collector = Collector()
    saved = {}
    buffers = {fd: b"" for fd in fds}
    # Time of the last framed line. Other output (the Brain's debug lines) must not count, or it
    # would hold off the missing-rows report and the timeout forever.
    last_frame, announced, last_scan = time.monotonic(), None, time.monotonic()
    try:
        while True:
            if fds:
                ready, _, _ = select.select(list(fds), [], [], 0.5)
            else:
                ready = []
                time.sleep(0.5)
            for fd in ready:
                try:
                    chunk = os.read(fd, 4096)
                except OSError:
                    chunk = b""
                if not chunk:
                    # The cable was pulled (or the Brain restarted): drop the port and look for it again.
                    print(f"{fds[fd]} disconnected. Plug the cable back into the Brain; rows received so far are kept.")
                    os.close(fd)
                    del fds[fd], buffers[fd]
                    continue
                buffers[fd] += chunk
                *lines, buffers[fd] = buffers[fd].split(b"\n")
                for raw in lines:
                    text = raw.decode("ascii", "replace")
                    if "#" in text:
                        last_frame = time.monotonic()
                    run = collector.feed(text)
                    if run:
                        digest = hashlib.sha256(collector.csv_text(run).encode("ascii")).hexdigest()
                        fingerprint = (run, digest)
                        try:
                            path = saved.get(fingerprint)
                            if path and path.exists() and hashlib.sha256(path.read_bytes()).hexdigest() == digest:
                                print(f"Run {run} was already saved at {path}.")
                            else:
                                path = report(collector, run, directory)
                                saved[fingerprint] = path
                        except (OSError, ValueError) as error:
                            print(f"Could not save run {run}: {error}. Hold Up and release to retry after fixing the destination.")
                            continue
                        if collector.runs[run]["requires_hash"]:
                            try:
                                confirm_saved(fd, run, collector.runs[run]["rows"], digest)
                                print(f"Confirmed saved run {run} to the Brain.")
                            except OSError as error:
                                print(f"File saved at {path}; USB confirmation failed: {error}. Hold Up and release to resend.")
                        if not watch:
                            return
            if (not fixed or watch) and time.monotonic() - last_scan > 1:
                last_scan = time.monotonic()
                for path in ports if fixed else brain_ports():
                    if path not in fds.values() and try_open(path):
                        buffers[next(fd for fd, name in fds.items() if name == path)] = b""
                        print(f"Listening on {path} again.")
            run = collector.current
            if run and not collector.complete(run) and time.monotonic() - last_frame > 1.5 and announced != (run, len(collector.runs[run]["data"])):
                # The send has gone quiet without a complete run: say what is missing.
                announced = (run, len(collector.runs[run]["data"]))
                missing = collector.missing(run)
                count = "unknown" if missing is None else len(missing)
                reason = f"{count} missing"
                if missing == [] and collector.runs[run]["requires_hash"]:
                    reason = "SHA256 mismatch" if collector.runs[run]["expected_hash"] else "waiting for SHA256 end frame"
                print(f"Run {run}: {len(collector.runs[run]['data'])} rows received, {reason} "
                      f"({collector.damaged} damaged lines). Hold Up and release again to fill them in.")
            if timeout_s and time.monotonic() - last_frame > timeout_s:
                sys.exit("Nothing complete received before the timeout.")
    except KeyboardInterrupt:
        print()
        sys.exit("Receiver stopped." if watch else "Stopped. Nothing was saved.")
    finally:
        for fd in fds:
            os.close(fd)


def from_file(path, directory):
    collector = Collector()
    done = None
    for text in Path(path).read_text(errors="replace").splitlines():
        done = collector.feed(text) or done
    # Prefer the newest complete run in the file.
    complete = [run for run in collector.runs if collector.complete(run)]
    if not complete:
        for run in collector.runs:
            missing = collector.missing(run)
            if missing == [] and collector.runs[run]["requires_hash"]:
                reason = "SHA256 mismatch" if collector.runs[run]["expected_hash"] else "SHA256 end frame missing"
            else:
                reason = "row count never arrived" if missing is None else f"{len(missing)} rows missing"
            print(f"Run {run}: {reason}.")
        sys.exit(f"{path}: no complete run ({collector.damaged} damaged lines).")
    report(collector, done if done in complete else complete[-1], directory)


def main():
    parser = argparse.ArgumentParser(description="Receive a recorded driver run over the Brain's USB cable.")
    parser.add_argument("--out", type=Path, default=Path("recordings"), help="folder for rec_NNN.csv (default: recordings)")
    parser.add_argument("--from-file", help="read saved terminal text instead of the USB port")
    parser.add_argument("--port", action="append",
                        help="serial port to read (repeatable); default: auto-detect V5 Brain user ports on Mac")
    parser.add_argument("--timeout", type=float, default=0, help="give up after this many quiet seconds (default: never)")
    parser.add_argument("--watch", action="store_true", help="wait for USB connections and keep receiving successive runs")
    args = parser.parse_args()
    if args.from_file:
        from_file(args.from_file, args.out)
    else:
        listen(args.out, args.timeout, args.port, args.watch)


if __name__ == "__main__":
    main()
