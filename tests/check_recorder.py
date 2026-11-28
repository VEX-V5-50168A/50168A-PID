#!/usr/bin/env python3
"""Run locally: python3 tests/check_recorder.py. Checks the recorder's button logic and file format,
then converts a simulated driver run into auton code and checks every generated step."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="50168a-recorder-") as tmp:
    tmp = Path(tmp)
    (tmp / "check.cpp").write_text(r'''
#include "recorder.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <vector>

int main(int, char** argv) {
  // SHA-256 padding, streaming updates and repeated digest reads match standard vectors.
  RecordingSha256 hash;
  char digest[65];
  hash.hex(digest);
  assert(strcmp(digest, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855") == 0);
  hash.update("a", 1); hash.update("bc", 2); hash.hex(digest);
  assert(strcmp(digest, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad") == 0);
  hash.hex(digest);
  assert(strcmp(digest, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad") == 0);
  RecordingSha256 boundary;
  const char vector[] = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
  boundary.update(vector, sizeof(vector) - 1); boundary.hex(digest);
  assert(strcmp(digest, "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1") == 0);
  char acknowledgement[128];
  const int body = snprintf(acknowledgement, sizeof(acknowledgement), "#A 000000AB 2 %s", digest);
  assert(recorder_frame(acknowledgement, sizeof(acknowledgement), body - 1) > 0);
  acknowledgement[strlen(acknowledgement) - 1] = '\0';
  assert(recorder_usb_ack_matches(acknowledgement, 0xAB, 2, digest));
  assert(!recorder_usb_ack_matches(acknowledgement, 0xAC, 2, digest));
  assert(!recorder_usb_ack_matches(acknowledgement, 0xAB, 3, digest));
  acknowledgement[20] ^= 1;
  assert(!recorder_usb_ack_matches(acknowledgement, 0xAB, 2, digest));

  typedef RecorderLogic L;
  L logic;
  assert(recorder_period_ms == 10); // A full run has 1500 samples at 100 Hz.
  // B alone does nothing; A while a stick is held does not arm (the zero point must be taken at rest).
  assert(logic.update(false, true, false, 0) == L::none);
  assert(logic.update(true, false, true, 0) == L::none && logic.state == L::idle);
  assert(logic.update(true, false, false, 10) == L::arm && logic.state == L::armed);
  assert(logic.countdown_seconds(10) == 3);
  assert(logic.countdown_seconds(1009) == 3);
  assert(logic.countdown_seconds(1010) == 2);
  assert(logic.countdown_seconds(2010) == 1);
  assert(logic.countdown_seconds(3010) == 0);
  // Driver input cannot skip the three-second countdown; B cancels even at its deadline.
  assert(logic.update(false, false, true, 20) == L::none && logic.state == L::armed);
  assert(logic.elapsed_ms(3000) == 0);
  assert(logic.update(false, false, false, 3000) == L::none);
  assert(logic.update(false, true, true, 3010) == L::cancel && logic.state == L::idle);
  // A again restarts the full countdown, including when the old deadline has arrived.
  assert(logic.update(true, false, false, 4000) == L::arm);
  assert(logic.update(true, false, false, 7000) == L::arm && logic.state == L::armed);
  assert(logic.update(false, false, false, 9990) == L::none);
  assert(logic.update(false, true, false, 10000) == L::cancel);
  // Recording starts automatically after the countdown, even with no driver input.
  assert(logic.update(true, false, false, 12000) == L::arm);
  assert(logic.update(false, false, false, 14990) == L::none);
  assert(logic.update(false, false, false, 15000) == L::start && logic.state == L::recording);
  assert(logic.elapsed_ms(15500) == 500);
  assert(logic.update(true, false, true, 15500) == L::none); // A is ignored while recording.
  assert(logic.update(false, false, true, 15000 + recorder_warn_ms - 10) == L::none);
  assert(logic.update(false, false, true, 15000 + recorder_warn_ms) == L::warn);
  assert(logic.update(false, false, true, 15000 + recorder_warn_ms + 10) == L::none); // Warns once.
  assert(logic.update(false, false, true, 15000 + recorder_limit_ms - 10) == L::none);
  assert(logic.update(false, false, true, 15000 + recorder_limit_ms) == L::finish && logic.state == L::idle);
  // B ends a run early, and the next run warns again.
  assert(logic.update(true, false, false, 30000) == L::arm);
  assert(logic.update(false, false, true, 33000) == L::start && !logic.warned);
  assert(logic.update(false, true, true, 34000) == L::finish && logic.state == L::idle);
  // A full run fits in memory at one sample per period.
  assert(recorder_capacity > recorder_limit_ms / recorder_period_ms);

  char line[128];
  RecorderSample s = {1500, -1.234f, 23.996f, 359.5f, 24, 23.5f, 11.9f, -3, 2.25f, 0.4f, 79.96f, -90, true, false, true};
  assert(recorder_csv_line(line, sizeof(line), s) > 0);
  assert(std::strcmp(line, "1500,-1.23,24.00,359.50,24.00,23.50,11.90,-3.00,2.25,0.40,80.0,-90,1,0,1\n") == 0);
  assert(recorder_csv_line(line, 10, s) == 0); // Too small a buffer is reported, never overrun.
  assert(recorder_csv_line(line, 112, RecorderSample{15000, -144.99f, -144.99f, 359.99f, -999.99f, -999.99f,
      -12.99f, -12.99f, -2.55f, -2.55f, -165.5f, -100, true, true, true}) > 0); // Worst case fits a row.

  // USB framing: standard CRC-16/CCITT-FALSE check value, and each line type round-trips its fields.
  assert(recorder_crc16("123456789", 9) == 0x29B1);
  {
    char begin[200]; // The firmware uses the same size for the start line.
    assert(recorder_usb_begin(begin, sizeof(begin), 0xAB, 2) > 0);
    assert(std::strncmp(begin, "#B 000000AB 2 t_ms,x_in,", 24) == 0);
    assert(std::strstr(begin, ",flippy*") != nullptr && begin[std::strlen(begin) - 1] == '\n');
    assert(recorder_usb_begin(begin, 100, 0xAB, 2) == 0);
  }
  assert(recorder_usb_end(line, sizeof(line), 0xAB, 2) == 19 && std::strncmp(line, "#E 000000AB 2*", 14) == 0);
  {
    char usb[160];
    const int n = recorder_usb_row(usb, sizeof(usb), 0xAB, 7, s);
    assert(n > 0 && n == int(std::strlen(usb)));
    assert(std::strncmp(usb, "#R 000000AB 7 1500,-1.23,", 25) == 0);
    const char* star = std::strchr(usb, '*');
    assert(star && std::strlen(star) == 6); // "*XXXX\n"
    unsigned crc = 0;
    assert(std::sscanf(star + 1, "%4X", &crc) == 1);
    assert(crc == recorder_crc16(usb + 1, size_t(star - usb - 1)));
    assert(recorder_usb_row(usb, 40, 0xAB, 7, s) == 0); // Too small: refused, never cut short.
  }

  // Simulated driver run, written with the real file format:
  //   forward 24 in, clamp, pause, turn right 90, forward 12 in switching the intake on halfway,
  //   raise the lift to 80 while standing, back up 6 in, intake off.
  FILE* out = std::fopen(argv[1], "w");
  std::fputs(recorder_csv_header, out);
  std::vector<RecorderSample> run;
  const double track = 11; // Inches between the two drive sides; only shapes left/right during the turn.
  double x = 0, y = 0, heading = 0, left = 0, right = 0, lift = 0;
  const int period_ms = static_cast<int>(recorder_period_ms);
  const double dt = period_ms / 1000.0;
  for (int t = 0; t <= 7500; t += period_ms) {
    double forward = 0, turn = 0; // Inches and degrees during one recording step.
    if (t > 0 && t <= 1500) forward = 16 * dt;
    if (t > 2600 && t <= 3500) turn = 100 * dt;
    if (t > 3500 && t <= 4500) forward = 12 * dt;
    if (t > 5000 && t <= 6000) lift += 80 * dt;
    if (t > 6300 && t <= 6800) forward = -12 * dt;
    heading += turn;
    x += forward * std::sin(heading * M_PI / 180);
    y += forward * std::cos(heading * M_PI / 180);
    left += forward + turn * M_PI / 180 * track / 2;
    right += forward - turn * M_PI / 180 * track / 2;
    RecorderSample row = {float(t), float(x), float(y), float(std::fmod(heading + 360, 360)),
        float(left), float(right), 0, 0, 0, 0, float(lift), (t >= 4000 && t < 7000) ? -90 : 0,
        t >= 2000, false, false};
    assert(recorder_csv_line(line, sizeof(line), row) > 0);
    std::fputs(line, out);
    run.push_back(row);
  }
  std::fclose(out);

  // The same run as the Brain sends it over USB: a first send that loses row 5 and damages row 9
  // (between unrelated debug output), then a second send (Up pressed again) that delivers everything.
  // An older, different run is mixed in and must not leak into the result.
  // argv[2] gets the first send only; argv[3] gets the first send followed by a second one.
  char frame[200];
  const uint32_t id = 0x12345678;
  const int rows = int(run.size());
  for (int send = 0; send < 2; ++send) {
    for (int file = send; file < 2; ++file) {
      FILE* usb = std::fopen(argv[2 + file], send == 0 ? "w" : "a");
      if (send == 0) {
        std::fputs("DRV F=0 T=0 N=3/3 ...\n", usb);
        recorder_usb_row(frame, sizeof(frame), 0xDEAD, 0, run[3]); std::fputs(frame, usb);
      }
      assert(recorder_usb_begin(frame, sizeof(frame), id, rows) > 0); std::fputs(frame, usb);
      for (int i = 0; i < rows; ++i) {
        assert(recorder_usb_row(frame, sizeof(frame), id, i, run[i]) > 0);
        if (send == 0 && i == 5) continue;       // Lost.
        if (send == 0 && i == 9) frame[20] ^= 1;  // One flipped bit: the CRC must reject it.
        std::fputs(frame, usb);
        if (i == 100) std::fputs("DRV F=12 T=-3 N=3/3 ...\n", usb);
      }
      assert(recorder_usb_end(frame, sizeof(frame), id, rows) > 0); std::fputs(frame, usb);
      std::fclose(usb);
    }
  }
}
''')
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=gnu++11", "-Wall", "-Wextra", "-Werror",
        "-I" + str(ROOT / "include"), str(tmp / "check.cpp"), "-o", str(tmp / "check"),
    ], check=True)
    subprocess.run([str(tmp / "check"), str(tmp / "rec_001.csv"), str(tmp / "usb_first.txt"),
                    str(tmp / "usb_both.txt")], check=True)

    # USB receive: the first send alone is incomplete (a lost row and a damaged one), so nothing is saved.
    receive = [sys.executable, str(ROOT / "tools/rec_receive.py"), "--out", str(tmp / "received")]
    first = subprocess.run(receive + ["--from-file", str(tmp / "usb_first.txt")], capture_output=True, text=True)
    assert first.returncode != 0 and "2 rows missing" in first.stdout + first.stderr, first
    assert not (tmp / "received").exists()
    # With the second send the gaps are filled, and the file matches what the SD card would hold.
    both = subprocess.run(receive + ["--from-file", str(tmp / "usb_both.txt")], capture_output=True, text=True)
    assert both.returncode == 0, both
    received = tmp / "received" / "rec_001.csv"
    assert received.read_text() == (tmp / "rec_001.csv").read_text(), "USB copy differs from the SD format"

    code = subprocess.run(
        [sys.executable, str(ROOT / "tools/rec_to_auton.py"), str(tmp / "rec_001.csv")],
        check=True, capture_output=True, text=True).stdout
    # Compare the steps only: comments carry times and distances for the reader.
    body = code[code.index("void override_auton() {"):]
    steps = [line.split("//")[0].strip() for line in body.splitlines()[1:-1]]
    expected = [
        r"chassis\.drive_distance\(24\.0, 0\);",
        r"chassis\.drive_stop\(hold\);",
        r"Grab\.set\(true\);",
        r"wait\((600|650), msec\);",             # The pause after clamping is kept.
        r"chassis\.turn_to_angle\(90\);",
        r"chassis\.drive_distance\(6\.0, 90\);",
        r"float_intake\.spin\(reverse, 90, pct\);",  # Mid-drive action: no stop before the next point.
        r"chassis\.drive_distance\(6\.0, 90\);",
        r"chassis\.drive_stop\(hold\);",
        r"dr4b_move_to\(80\);",                  # Standing still: wait for the lift.
        r"wait\((300|350), msec\);",
        r"chassis\.drive_distance\(-6\.0, 90\);",  # Backing up needs no turn: the point is behind.
        r"chassis\.drive_stop\(hold\);",
        r"float_intake\.stop\(brake\);",
    ]
    assert len(steps) == len(expected), code
    for step, pattern in zip(steps, expected):
        assert re.fullmatch(pattern, step), f"{step!r} does not match {pattern!r}\n{code}"
    assert "back 6.0 in" in body and "forward 24.0 in" in body, code

    # A real recording (tests/fixtures/rec_lift_up_down.csv): standing still, the lift went up, down,
    # up and down again with no long pauses. Each change of direction must be its own move, in order;
    # a version that only compared start and end produced a single dr4b_move_to(0).
    lift_code = subprocess.run(
        [sys.executable, str(ROOT / "tools/rec_to_auton.py"), str(ROOT / "tests/fixtures/rec_lift_up_down.csv")],
        check=True, capture_output=True, text=True).stdout
    targets = re.findall(r"dr4b_move_to\((-?\d+)", lift_code)
    assert targets == ["19", "0", "12", "0"] or targets == ["19", "0", "13", "0"], lift_code
    assert "drive_distance" not in lift_code and "turn_to_angle" not in lift_code, lift_code  # It never drove.

    # Lift patterns while standing still, one sample every 10 ms. Each must replay the same lift
    # commands, in order, with no invented or lost moves and no invented waits.
    import random
    def lift_csv(path, segments, seed=0):
        """segments: (duration_ms, end_angle, noise_deg); the lift ramps linearly to end_angle."""
        rng, angle, t, rows = random.Random(seed), segments[0][1], 0, []
        for duration, end, noise in segments:
            start, steps = angle, max(1, duration // 10)
            for k in range(steps):
                angle = start + (end - start) * (k + 1) / steps
                rows.append(f"{t},0,0,0,0,0,0,0,0,0,{angle + rng.uniform(-noise, noise):.1f},0,0,0,0")
                t += 10
        path.write_text("t_ms,x_in,y_in,heading_deg,left_in,right_in,left_volt,right_volt,left_amp,right_amp,"
                        "lift_deg,intake_pct,grab,rotate,flippy\n" + "\n".join(rows) + "\n")
        return path
    def lift_steps(segments, seed=0):
        out = subprocess.run([sys.executable, str(ROOT / "tools/rec_to_auton.py"),
                              str(lift_csv(tmp / "lift_case.csv", segments, seed))],
                             check=True, capture_output=True, text=True).stdout
        body = out[out.index("{") + 1:out.rindex("}")]
        return [line.split("//")[0].strip() for line in body.splitlines() if line.strip() and "//" != line.strip()[:2]]
    lift_cases = {
        # Straight back down from the top: two moves and no wait in between.
        # A fast turn (2 degrees per sample) leaves only the peak sample near the peak.
        "up then straight down": ([(300, 0, 0), (150, 30, 0), (150, 0, 0), (1500, 0, 0)],
                                  ["dr4b_move_to(30);", "dr4b_move_to(0);"]),
        "quick oscillation": ([(300, 0, 0)] + [(200, a, 0) for a in (20, 0, 20, 0, 20)] + [(500, 20, 0)],
                              ["dr4b_move_to(20);", "dr4b_move_to(0);"] * 2 + ["dr4b_move_to(20);"]),
        # Small taps add up instead of each being too small to count.
        "five 4-degree taps": ([(300, 0, 0)] + [seg for k in range(1, 6) for seg in ((80, 4 * k, 0), (500, 4 * k, 0))],
                               ["dr4b_move_to(20);"]),
        # A pause halfway up survives a wobbling hold.
        "pause halfway, wobbly hold": ([(300, 0, 0), (400, 18, 0), (600, 18, 0.8), (400, 36, 0), (800, 36, 0)],
                                       ["dr4b_move_to(18);", r"wait\((600|650), msec\);", "dr4b_move_to(36);"]),
        # An overshoot that settles back is one move to where it settled.
        "overshoot settles back": ([(300, 0, 0), (500, 34, 0), (150, 29.5, 0), (100, 30, 0), (1500, 30, 0)],
                                   ["dr4b_move_to(30);"]),
        # Very slow movement is still one move.
        "slow creep": ([(300, 0, 0), (8000, 20, 0), (500, 20, 0)], ["dr4b_move_to(20);"]),
        # Jitter on a long hold is not a move.
        "jitter only": ([(300, 30, 0), (4000, 30, 1.5)], ["dr4b_move_to(30);", ]),
    }
    for label, (segments, expected) in lift_cases.items():
        got = lift_steps(segments)
        if label == "jitter only":
            got = [step for step in got if step.startswith("dr4b")]
            assert len(got) == 1 and abs(int(re.findall(r"\d+", got[0])[1]) - 30) <= 3, (label, got)
            continue
        assert len(got) == len(expected) and all(re.fullmatch(e, g) for e, g in zip(
            [x if x.startswith("wait\\") else re.escape(x) for x in expected], got)), (label, got)

    # Live receive over a real terminal device (a pseudo-terminal stands in for the Brain's USB port):
    # the first send leaves gaps, the script asks for Up again, and the second send completes the run.
    import fcntl, pty, time
    master, slave = pty.openpty()
    fcntl.fcntl(master, fcntl.F_SETFL, os.O_NONBLOCK)
    live = subprocess.Popen(receive[:2] + ["--out", str(tmp / "live"), "--port", os.ttyname(slave), "--timeout", "20"],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(1)  # Let the script open and flush the port before the Brain "sends".
    first_send = (tmp / "usb_first.txt").read_bytes()
    second_send = (tmp / "usb_both.txt").read_bytes()[len(first_send):]
    for data in (first_send, second_send):
        sent = 0
        # The script saves and exits as soon as the run is complete, which can be partway through the
        # second send; nobody reads the rest then, so stop writing instead of waiting on a full buffer.
        while sent < len(data) and live.poll() is None:
            try:
                sent += os.write(master, data[sent:sent + 300])  # Pieces that split lines, like a real port.
            except BlockingIOError:
                time.sleep(0.01)
        # No frames for 2.5 s, but the Brain keeps printing debug lines: the script must still report.
        for _ in range(12):
            if live.poll() is None:
                try:
                    os.write(master, b"DRV F=0 T=0 N=3/3 ...\n")
                except BlockingIOError:
                    pass
            time.sleep(0.2)
    output = live.communicate(timeout=20)[0]
    os.close(master); os.close(slave)
    assert live.returncode == 0, output
    assert "2 missing" in output and "Hold Up and release again" in output, output
    assert (tmp / "live" / "rec_001.csv").read_text() == (tmp / "rec_001.csv").read_text(), output

    # A pulled cable: the script says so, keeps running without spinning, and gives up at the timeout.
    master, slave = pty.openpty()
    pulled = subprocess.Popen(receive[:2] + ["--out", str(tmp / "pulled"), "--port", os.ttyname(slave), "--timeout", "3"],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    os.close(slave)
    time.sleep(1)
    os.write(master, first_send[:2000])
    time.sleep(0.3)
    os.close(master)
    output = pulled.communicate(timeout=15)[0]
    assert pulled.returncode != 0 and "disconnected" in output and "timeout" in output, output
    assert not (tmp / "pulled").exists()

    # Background mode starts before USB exists, receives successive runs, and ignores resends.
    import select
    alias = tmp / "brain-port"
    watched = subprocess.Popen(
        [sys.executable, "-B", "-u", str(ROOT / "tools/rec_receive.py"), "--watch", "--port", str(alias),
         "--out", str(tmp / "watched"), "--timeout", "15"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    )
    watch_output = b""

    def watch_says(message):
        global watch_output
        deadline = time.monotonic() + 5
        while message.encode() not in watch_output and time.monotonic() < deadline:
            ready, _, _ = select.select([watched.stdout], [], [], 0.1)
            if ready:
                chunk = os.read(watched.stdout.fileno(), 4096)
                if not chunk:
                    break
                watch_output += chunk
        assert message.encode() in watch_output, watch_output.decode()

    def send_to_watch(data):
        sent = 0
        deadline = time.monotonic() + 5
        while sent < len(data) and time.monotonic() < deadline:
            try:
                sent += os.write(master, data[sent:sent + 300])
            except BlockingIOError:
                time.sleep(0.01)
        assert sent == len(data)

    master = slave = None
    try:
        watch_says("Waiting for a Brain")
        master, slave = pty.openpty()
        fcntl.fcntl(master, fcntl.F_SETFL, os.O_NONBLOCK)
        alias.symlink_to(os.ttyname(slave))
        watch_says(f"Listening on {alias}")
        send_to_watch(second_send)
        watch_says("Saved")
        assert (tmp / "watched/rec_001.csv").read_bytes() == (tmp / "rec_001.csv").read_bytes()
        send_to_watch(second_send)
        watch_says("already saved")
        assert not (tmp / "watched/rec_002.csv").exists()
        os.close(master); os.close(slave)
        master = slave = None
        alias.unlink()
        watch_says("disconnected")
        watch_output = b""

        # A reboot can reuse an uptime-based id. Different data must still be saved.
        import binascii
        changed = []
        for raw in second_send.decode().splitlines():
            if raw.startswith("#R 12345678 0 "):
                body = raw[1:raw.rindex("*")]
                prefix, _, csv = body.rpartition(" ")
                body = prefix + " " + csv.replace("0,", "1,", 1)
                raw = f"#{body}*{binascii.crc_hqx(body.encode(), 0xFFFF):04X}"
            changed.append(raw)
        master, slave = pty.openpty()
        fcntl.fcntl(master, fcntl.F_SETFL, os.O_NONBLOCK)
        alias.symlink_to(os.ttyname(slave))
        watch_says(f"Listening on {alias}")
        send_to_watch(("\n".join(changed) + "\n").encode())
        watch_says("rec_002.csv")
        assert (tmp / "watched/rec_002.csv").read_text() != (tmp / "watched/rec_001.csv").read_text()
    finally:
        if watched.poll() is None:
            watched.terminate()
        watched.communicate(timeout=5)
        for fd in (master, slave):
            if fd is not None:
                os.close(fd)

    # Receiver details: a cut-off frame glued to a whole one, and an id reused by different contents.
    import importlib.util
    spec = importlib.util.spec_from_file_location("rec_receive", ROOT / "tools/rec_receive.py")
    rec_receive = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rec_receive)
    # Automatic discovery opens the V5 Brain's user port and leaves download/other devices alone.
    from types import SimpleNamespace
    from unittest.mock import patch
    devices = '''+-o IOUSBHostInterface@1
  "idVendor" = 10376
  "idProduct" = 1281
  "IOCalloutDevice" = "/dev/cu.usbmodem1011"
+-o IOUSBHostInterface@3
  "idVendor" = 10376
  "idProduct" = 1281
  "IOCalloutDevice" = "/dev/cu.usbmodem1013"
+-o Controller
  "idVendor" = 10376
  "idProduct" = 1283
  "IOCalloutDevice" = "/dev/cu.usbmodem1022"
+-o Other
  "idVendor" = 4660
  "idProduct" = 1281
  "IOCalloutDevice" = "/dev/cu.usbmodem1033"
'''
    with patch.object(rec_receive.sys, "platform", "darwin"):
        with patch.object(rec_receive.subprocess, "run", return_value=SimpleNamespace(stdout=devices)):
            assert rec_receive.brain_ports() == ["/dev/cu.usbmodem1013"]
        with patch.object(rec_receive.subprocess, "run", return_value=SimpleNamespace(stdout="")):
            assert rec_receive.brain_ports() == []
    import binascii, contextlib, io
    def frame(body):
        return f"#{body}*{binascii.crc_hqx(body.encode(), 0xFFFF):04X}"
    c = rec_receive.Collector()
    assert c.feed(frame("B 00000001 2 a,b")) is None
    assert c.feed("#R 00000001 0 1,2" + frame("R 00000001 1 3,4")) is None  # Lost "*CRC": keep the whole frame.
    assert c.runs["00000001"]["data"] == {1: "3,4"}
    assert c.feed(frame("R 00000001 0 1,2")) == "00000001"
    assert c.csv_text("00000001") == "a,b\n1,2\n3,4\n"
    c = rec_receive.Collector()
    c.feed(frame("B 00000002 3 a,b")); c.feed(frame("R 00000002 0 9,9")); c.feed(frame("R 00000002 1 9,9"))
    with contextlib.redirect_stdout(io.StringIO()) as said:
        c.feed(frame("B 00000002 2 a,b"))  # Different row count under the same id: start over.
    assert "different contents" in said.getvalue() and c.runs["00000002"]["data"] == {}
    assert c.feed(frame("R 00000002 0 1,2")) is None and c.feed(frame("R 00000002 1 3,4")) == "00000002"

    import hashlib
    whole_hash = hashlib.sha256(b"a,b\n1,2\n3,4\n").hexdigest()
    c = rec_receive.Collector()
    c.feed(frame("B 00000003 2 SHA256 a,b"))
    c.feed(frame("R 00000003 0 1,2"))
    assert c.feed(frame("R 00000003 1 3,4")) is None and not c.complete("00000003")
    assert c.feed(frame("E 00000003 2 " + "0" * 64)) is None  # Valid line CRC, wrong whole-file hash.
    assert not c.complete("00000003")
    assert c.feed(frame("E 00000003 2 " + whole_hash)) == "00000003"
    saved_path = rec_receive.save(c, "00000003", tmp / "hash-save")
    assert hashlib.sha256(saved_path.read_bytes()).hexdigest() == whole_hash
    with patch.object(rec_receive.os, "fsync", side_effect=OSError("disk full")):
        try:
            rec_receive.save(c, "00000003", tmp / "failed-save")
            raise AssertionError("a failed disk sync must prevent publishing the file")
        except OSError as error:
            assert "disk full" in str(error)
    assert list((tmp / "failed-save").iterdir()) == []

    # The path page: built from the same recording, its data matches the converter, and its script parses.
    import json, shutil
    page_path = tmp / "rec_plot.html"
    subprocess.run([sys.executable, str(ROOT / "tools/rec_plot.py"), str(tmp / "rec_001.csv"), "--out", str(page_path)],
                   check=True, capture_output=True, text=True)
    page = page_path.read_text()
    data = json.loads(re.search(r'<script type="application/json" id="data">(.*?)</script>', page, re.S)[1])
    points = [(p["x"], p["y"]) for p in data["plan"] if p["kind"] == "point"]
    assert len(points) == 4, points
    for actual, expected_point in zip(points, [(0, 24), (6, 24), (12, 24), (6, 24)]):
        assert all(abs(a-b) < 1e-6 for a,b in zip(actual, expected_point)), points
    assert "drive_to_point(" not in code
    assert [e["label"] for e in data["events"]] == ["Clamp on", "Intake in", "Lift → 80°", "Intake off"], data["events"]
    assert len(data["samples"]) == len((tmp / "rec_001.csv").read_text().splitlines()) - 1
    headings = [s[6] for s in data["samples"]]
    assert max(headings) == 90.0 and min(headings) == 0.0  # The 90-degree right turn, unwrapped.
    if shutil.which("node"):
        script = re.search(r'<script>\n(.*?)</script>', page, re.S)[1]
        (tmp / "rec_plot.js").write_text(script)
        subprocess.run(["node", "--check", str(tmp / "rec_plot.js")], check=True)

    # The generated function must compile against the names it uses.
    (tmp / "generated.cpp").write_text('''
enum Unit { msec, pct }; enum Brake { hold, brake }; enum Direction { forward, reverse };
struct Chassis { void drive_distance(float, float) {} void turn_to_angle(float) {} void drive_stop(Brake) {} } chassis;
struct Motor { void spin(Direction, double, Unit) {} void stop(Brake) {} } float_intake;
struct Output { void set(bool) {} } Grab, Rotate, Flippy;
void wait(double, Unit) {}
void dr4b_move_to(double, double = 100, bool = true) {}
bool dr4b_wait_for(double, double = 3000) { return true; }
''' + code + "int main() { override_auton(); }\n")
    subprocess.run([os.environ.get("CXX", "clang++"), "-std=gnu++11", "-Wall", "-Wextra", "-Werror",
                    str(tmp / "generated.cpp"), "-o", str(tmp / "generated")], check=True)
    subprocess.run([str(tmp / "generated")], check=True)

    # Installing a generated route replaces its function and keeps surrounding source intact.
    spec = importlib.util.spec_from_file_location("rec_to_auton", ROOT / "tools/rec_to_auton.py")
    rec_to_auton = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rec_to_auton)
    prefix = '''#include "vex.h"
/*
void override_auton() { fake(); }
*/
const char* outside = R"route(
void override_auton() { fake(); }
)route";
void default_constants() { keep_constants(); }

'''
    original_function = r'''void override_auton() {
  const char* text = "escaped \" braces } {";
  const char* raw = R"tag({ raw } " })tag";
  const char brace = '}';
  // } ignored {
  /* } ignored { */
  if (true) { old_motion(); }
}'''
    suffix = "\n\nvoid another_route() { keep_route(); }\n"
    source = prefix + original_function + suffix
    target = tmp / "autons_install.cpp"
    target.write_text(source)
    target.chmod(0o640)
    command = [sys.executable, "-B", str(ROOT / "tools/rec_to_auton.py"), str(tmp / "rec_001.csv"), "--install", str(target)]
    installed = subprocess.run(command, capture_output=True, text=True)
    assert installed.returncode == 0 and "Installed override_auton()" in installed.stdout, installed
    updated = target.read_bytes()
    assert updated.startswith(prefix.encode()) and updated.endswith(suffix.encode())
    assert "old_motion" not in updated.decode() and "drive_distance(24.0, 0)" in updated.decode()
    assert updated.count(b"// Generated by tools/rec_to_auton.py") == 1
    assert target.stat().st_mode & 0o777 == 0o640
    timestamp = target.stat().st_mtime_ns
    subprocess.run(command, check=True, capture_output=True)
    assert target.read_bytes() == updated and target.stat().st_mtime_ns == timestamp
    subprocess.run(command[:3] + [str(ROOT / "tests/fixtures/rec_lift_up_down.csv")] + command[4:],
                   check=True, capture_output=True)
    updated = target.read_text()
    assert updated.startswith(prefix) and updated.endswith(suffix)
    assert updated.count("// Generated by tools/rec_to_auton.py") == 1
    assert "dr4b_move_to" in updated and "drive_distance" not in updated
    rec_to_auton.install(code.replace("override_auton", "another_route"), "another_route", target)
    updated = target.read_text()
    assert "keep_route" not in updated and "dr4b_move_to" in updated
    assert updated.count("// Generated by tools/rec_to_auton.py") == 2

    target.write_bytes(source.replace("\n", "\r\n").encode())
    subprocess.run(command, check=True, capture_output=True)
    updated = target.read_bytes()
    assert updated.startswith(prefix.replace("\n", "\r\n").encode())
    assert updated.endswith(suffix.replace("\n", "\r\n").encode())
    assert updated.count(b"\n") == updated.count(b"\r\n")

    # Invalid sources and failed writes keep the existing program intact.
    for invalid in (prefix + suffix, source + "\nvoid override_auton() {}\n", prefix + "void override_auton() {"):
        target.write_text(invalid)
        result = subprocess.run(command, capture_output=True, text=True)
        assert result.returncode != 0 and target.read_text() == invalid, result
    target.write_text(source)
    with patch.object(rec_to_auton.os, "replace", side_effect=OSError("write failed")):
        try:
            rec_to_auton.install(code, "override_auton", target)
            raise AssertionError("a failed replacement must be reported")
        except OSError as error:
            assert "write failed" in str(error)
    assert target.read_text() == source and not list(tmp.glob(".autons_install.cpp.*.tmp"))
    newer_source = source + "// concurrent edit\n"
    with patch.object(rec_to_auton.os, "fsync", side_effect=lambda fd: target.write_text(newer_source)):
        try:
            rec_to_auton.install(code, "override_auton", target)
            raise AssertionError("a concurrent source edit must be preserved")
        except OSError as error:
            assert "changed during generation" in str(error)
    assert target.read_text() == newer_source and not list(tmp.glob(".autons_install.cpp.*.tmp"))

    # Exercise the actual recorder, including its sample schedule, status and SD buffer.
    (tmp / "vex.h").write_text(r'''
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
namespace vex {
enum voltageUnits { volt };
enum currentUnits { amp };
enum brakeType { brake };
extern double now;
struct timer { static uint32_t system() { return static_cast<uint32_t>(now); } };
struct button { bool pressed = false; bool pressing() { return pressed; } };
struct controller { button ButtonA, ButtonB, ButtonUp; };
struct inertial {
  bool connected = true;
  bool installed() { return connected; }
  bool isCalibrating() { return false; }
};
struct drive {
  inertial Gyro;
  int stops = 0, resets = 0;
  float get_X_position() { return 0; }
  float get_Y_position() { return 0; }
  float get_absolute_heading() { return 0; }
  float get_left_position_in() { return 0; }
  float get_right_position_in() { return 0; }
  void set_coordinates(float, float, float) { ++resets; }
  void drive_stop(brakeType) { ++stops; }
};
struct motor {
  int stops = 0;
  float voltage(voltageUnits) { return 0; }
  float current(currentUnits) { return 0; }
  void stop(brakeType) { ++stops; }
};
struct output { bool value() { return false; } };
struct sdcard {
  std::map<std::string, std::string> files;
  bool inserted = true;
  bool isInserted() { return inserted; }
  bool exists(const char* name) { return files.count(name); }
  int32_t savefile(const char* name, uint8_t* data, int32_t size) {
    files[name] = std::string(reinterpret_cast<char*>(data), size);
    return size;
  }
};
struct brain { sdcard SDcard; };
}
using namespace vex;
extern brain Brain;
extern controller Controller;
extern drive chassis;
extern motor LF, RF, float_intake;
extern output Grab, Rotate, Flippy;
double dr4b_angle();
void dr4b_hold();
int32_t vexSerialReadChar(uint32_t channel);
''')
    (tmp / "recorder_check.cpp").write_text(r'''
#include "vex.h"
#include "recorder.h"
#include "pin_aim.h"
#include <cassert>
#include <fstream>
#include <sstream>
#include <vector>
double vex::now = 0;
brain Brain;
controller Controller;
drive chassis;
motor LF, RF, float_intake;
output Grab, Rotate, Flippy;
int lift_holds = 0;
double dr4b_angle() { return 0; }
void dr4b_hold() { ++lift_holds; }
std::string serial_input;
size_t serial_position = 0;
int32_t vexSerialReadChar(uint32_t) {
  if (serial_position == serial_input.size()) return -1;
  return static_cast<unsigned char>(serial_input[serial_position++]);
}
const char* usb_path = nullptr;
void tick(double time, bool input = false, bool allowed = true) {
  static pin_aim::UpButton up_button;
  vex::now = time;
  const auto action = up_button.update(Controller.ButtonUp.pressing(), !recorder_counting_down(),
                                       allowed && recorder_can_send(), vex::timer::system());
  recorder_tick(allowed, true, input || action == pin_aim::UpAction::aim || Controller.ButtonUp.pressing(),
                0, time, action == pin_aim::UpAction::send_run);
}
std::vector<int> times(const char* name) {
  std::istringstream csv(Brain.SDcard.files.at(name));
  std::string line;
  std::getline(csv, line);
  assert(line + "\n" == recorder_csv_header);
  std::vector<int> values;
  while (std::getline(csv, line)) values.push_back(std::stoi(line));
  return values;
}
int main(int, char** argv) {
  usb_path = argv[1];
  assert(!recorder_can_send());
  Controller.ButtonA.pressed = true;
  tick(0);
  assert(recorder_counting_down() && strstr(recorder_status(), "in 3"));
  assert(strcmp(recorder_take_rumble(), ".") == 0 && !recorder_take_rumble());
  assert(chassis.stops == 1 && float_intake.stops == 1 && lift_holds == 1);
  Controller.ButtonA.pressed = false;
  tick(10, true); // Early input cannot start the recording.
  tick(1000, true); assert(recorder_counting_down() && strstr(recorder_status(), "in 2"));
  tick(2000); assert(strstr(recorder_status(), "in 1"));
  tick(2990); assert(recorder_counting_down() && Brain.SDcard.files.empty());
  tick(3000); assert(!recorder_counting_down() && strcmp(recorder_take_rumble(), "-") == 0);
  assert(!recorder_can_send()); // Paired with a real sample, an active run still belongs to the driver.
  for (int elapsed = 10; elapsed < 15000; elapsed += 10) {
    tick(3000 + elapsed);
    if (elapsed == 12000) assert(strcmp(recorder_take_rumble(), ".") == 0);
  }
  tick(18000);
  const auto full = times("rec_001.csv");
  assert(full.size() == 1500 && full.front() == 0 && full.back() == 14990);
  for (int i = 0; i < 1500; ++i) assert(full[i] == i * 10);
  assert(strstr(recorder_status(), "Saved rec_001") && strcmp(recorder_take_rumble(), "-") == 0);
  // B after a finished run only clears the message; the run is still in memory for Up.
  Controller.ButtonB.pressed = true; tick(18100);
  Controller.ButtonB.pressed = false; tick(18110);
  assert(strspn(recorder_status(), " ") == 19 && !recorder_counting_down() && !recorder_sending());

  // A late iteration must not invent rows at 10/20 ms or burst on repeated calls.
  Controller.ButtonA.pressed = true; tick(20000);
  Controller.ButtonA.pressed = false; tick(23000);
  tick(23027); tick(23027); tick(23032); tick(23037);
  Controller.ButtonB.pressed = true; tick(23038);
  assert((times("rec_002.csv") == std::vector<int>{0, 27, 37}));

  // A held button does not restart the countdown. A fresh press does; B cancels at zero.
  Controller.ButtonB.pressed = false;
  Controller.ButtonA.pressed = true; tick(25000); tick(25500);
  Controller.ButtonA.pressed = false; tick(25510);
  Controller.ButtonA.pressed = true; tick(26000);
  Controller.ButtonA.pressed = false; tick(26010); tick(28000);
  assert(recorder_counting_down() && strstr(recorder_status(), "in 1"));
  Controller.ButtonB.pressed = true; tick(29000);
  assert(!recorder_counting_down() && strstr(recorder_status(), "cancelled"));
  assert(Brain.SDcard.files.size() == 2);

  // Connecting competition control cancels preparation, and a missing IMU cannot arm.
  Controller.ButtonB.pressed = false;
  Controller.ButtonA.pressed = true; tick(31000);
  Controller.ButtonA.pressed = false; tick(31010, false, false);
  assert(!recorder_counting_down());
  chassis.Gyro.connected = false;
  Controller.ButtonA.pressed = true; tick(33000);
  assert(!recorder_counting_down() && strstr(recorder_status(), "IMU not ready"));
  Controller.ButtonA.pressed = false; tick(33010);
  chassis.Gyro.connected = true;

  // --- No SD card: the run stays in memory and goes out over USB (stdout) on Up. ---
  Brain.SDcard.inserted = false;
  FILE* usb = std::freopen(usb_path, "w", stdout);
  assert(usb);
  auto press = [](button& b, double time) { b.pressed = true; tick(time); b.pressed = false; tick(time + 10); };
  auto record = [&](double time, double length) {   // Countdown, then `length` ms of driving, then B.
    for (double t = time + 20; t < time + 3000 + length; t += 10) tick(t, true);
    press(Controller.ButtonB, time + 3000 + length);
  };
  auto send_gesture = [&](double release_ms) {
    Controller.ButtonUp.pressed = true; tick(release_ms - pin_aim::send_hold_ms);
    Controller.ButtonUp.pressed = false; tick(release_ms);
  };
  auto send_all = [&](double time) {
    send_gesture(time);
    for (int i = 0; recorder_sending(); ++i) { assert(i < 1000); tick(time + 20 + i * 10); }
  };
  press(Controller.ButtonA, 40000);
  record(40000, 200);
  assert(strstr(recorder_status(), "hold Up USB") && Brain.SDcard.files.size() == 2);
  assert(recorder_can_send());
  Controller.ButtonUp.pressed = true; tick(43500); tick(43750);
  Controller.ButtonUp.pressed = false; tick(43760);
  assert(!recorder_sending() && recorder_can_send()); // A short tap arms pickup with a completed run.
  press(Controller.ButtonUp, 43800); // Disarm before starting the next recording.

  // A new recording would replace it: A warns first, and a second A only counts within 3 seconds.
  press(Controller.ButtonA, 44000);
  assert(!recorder_counting_down() && strstr(recorder_status(), "Not saved! A again"));
  press(Controller.ButtonA, 48000);  // Too late: warns again instead of dropping the run.
  assert(!recorder_counting_down() && strstr(recorder_status(), "Not saved"));

  // Up sends it, then waits for the computer to verify and save. A timeout keeps it unsaved.
  send_all(50000);
  assert(strstr(recorder_status(), "PC verifying file"));
  tick(55100);
  assert(strstr(recorder_status(), "No ACK"));
  press(Controller.ButtonA, 55200);
  assert(!recorder_counting_down() && strstr(recorder_status(), "Not saved"));

  // B stops a send; Up starts it over.
  send_gesture(55900);
  assert(recorder_sending() && !recorder_can_send());
  press(Controller.ButtonB, 55920);
  assert(!recorder_sending() && strstr(recorder_status(), "USB send stopped"));

  // A run cut off partway (competition control connected) is dropped, never sent under an old id.
  press(Controller.ButtonA, 56000); press(Controller.ButtonA, 56500);  // Confirmed within 3 s.
  assert(recorder_counting_down());
  for (double t = 56520; t < 59600; t += 10) tick(t, true);
  tick(59610, true, false);
  send_gesture(60300);
  assert(!recorder_sending() && !recorder_can_send());

  press(Controller.ButtonUp, 60400); // Cancel pickup: no completed run was available to send.

  // A complete new run gets a new id and is sent whole.
  press(Controller.ButtonA, 62000);  // Nothing unsaved is left, so no warning.
  assert(recorder_counting_down());
  record(62000, 300);
  send_all(66000);
  std::fflush(stdout);

  // A wrong-id or wrong-hash confirmation cannot mark the recording saved.
  std::ifstream wire(usb_path);
  std::string line, end_line;
  while (std::getline(wire, line)) if (line.compare(0, 3, "#E ") == 0) end_line = line;
  unsigned long last_id = 0;
  int last_rows = 0;
  char last_hash[65];
  assert(sscanf(end_line.c_str(), "#E %8lx %d %64[0123456789abcdef]", &last_id, &last_rows, last_hash) == 3);
  auto ack = [&](unsigned long id, const char* hash) {
    char frame[128];
    const int n = snprintf(frame, sizeof(frame), "#A %08lX %d %s", id, last_rows, hash);
    assert(recorder_frame(frame, sizeof(frame), n - 1) > 0);
    return std::string(frame);
  };
  serial_input += ack(last_id ^ 1, last_hash); tick(67000);
  assert(strstr(recorder_status(), "PC verifying"));
  char wrong_hash[65]; strcpy(wrong_hash, last_hash); wrong_hash[0] = last_hash[0] == '0' ? '1' : '0';
  serial_input += ack(last_id, wrong_hash); tick(67010);
  assert(strstr(recorder_status(), "PC verifying"));
  const std::string confirmation = ack(last_id, last_hash);
  serial_input += confirmation.substr(0, 40); tick(67020);
  assert(strstr(recorder_status(), "PC verifying"));
  serial_input += confirmation.substr(40); tick(67030);
  assert(strstr(recorder_status(), "PC saved: SHA256 OK"));
  assert(strcmp(recorder_take_rumble(), ". .") == 0);
  // B dismisses the message: back to the normal driving screen (row 2 blanked by 19 spaces).
  press(Controller.ButtonB, 67500);
  assert(strlen(recorder_status()) == 19 && strspn(recorder_status(), " ") == 19);
  assert(!recorder_counting_down() && !recorder_sending() && !recorder_take_rumble());
  press(Controller.ButtonA, 68000);
  assert(recorder_counting_down()); // Confirmed saved, so a new recording needs no overwrite warning.
  std::fclose(usb);
}
''')
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=gnu++11", "-Wall", "-Wextra", "-Werror",
        "-I" + str(tmp), "-I" + str(ROOT / "include"), str(tmp / "recorder_check.cpp"),
        str(ROOT / "src/recorder.cpp"), "-o", str(tmp / "recorder_check"),
    ], check=True)
    subprocess.run([str(tmp / "recorder_check"), str(tmp / "firmware_usb.txt")], check=True)
    sent = (tmp / "firmware_usb.txt").read_text()
    ids = sorted({line.split()[1] for line in sent.splitlines() if line.startswith("#B ")})
    assert len(ids) == 2, sent[:500]  # The first run (sent, then stopped) and the last run.
    assert not [line for line in sent.splitlines() if line and not line.startswith("#")], "only framed lines"
    got = subprocess.run(receive + ["--out", str(tmp / "fw"), "--from-file", str(tmp / "firmware_usb.txt")],
                         capture_output=True, text=True)
    assert got.returncode == 0, got
    rows = (tmp / "fw" / "rec_001.csv").read_text().splitlines()
    assert rows[0].startswith("t_ms,x_in,") and rows[0].endswith(",flippy"), rows[0]
    assert len(rows) == 1 + 30, len(rows)  # The newest complete run: 300 ms at 10 ms.

    # Send the actual firmware's final run through a live USB substitute and receive its disk ACK.
    final_send = sent[sent.rfind("#B "):].encode("ascii")
    final_csv = (tmp / "fw/rec_001.csv").read_bytes()
    final_hash = hashlib.sha256(final_csv).hexdigest()
    master, slave = pty.openpty()
    verified = subprocess.Popen(
        [sys.executable, "-B", "-u", str(ROOT / "tools/rec_receive.py"), "--watch", "--port", os.ttyname(slave),
         "--out", str(tmp / "verified"), "--timeout", "10"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    )
    try:
        assert select.select([verified.stdout], [], [], 5)[0]
        assert b"Listening" in verified.stdout.readline()
        for _ in range(2):  # A lost ACK is recovered by resending, with one CSV on disk.
            os.write(master, final_send)
            acknowledgement = b""
            deadline = time.monotonic() + 5
            while b"\n" not in acknowledgement and time.monotonic() < deadline:
                ready, _, _ = select.select([master], [], [], 0.1)
                if ready:
                    acknowledgement += os.read(master, 4096)
            expected_body = f"A {ids[-1]} 30 {final_hash}"
            assert acknowledgement.decode() == frame(expected_body) + "\n", acknowledgement
            assert (tmp / "verified/rec_001.csv").read_bytes() == final_csv
            assert not (tmp / "verified/rec_002.csv").exists()
    finally:
        verified.terminate()
        verified.communicate(timeout=5)
        os.close(master); os.close(slave)

    print("PASS: recorder countdown/rumble/restart/cancel, 1500 samples at 10 ms, late-loop timestamps, CSV rows, "
          "USB send on Up/stop/unsaved warning/cut-off run/new ids, B dismisses status, USB framing/CRC/resend/foreign run/glued frame/reused id, "
          "live port with debug noise/pulled cable, background receive/hotplug/resend/reused id, "
          "SHA256 vectors/whole-file mismatch/disk failure/readback/ACK/ACK retry and rejection, "
          "run-to-auton conversion (drives, turn, reversal, mid-drive action, lift, lift up/down/up/down, lift taps/overshoot/creep/wobbly pause/jitter, pauses), "
          "automatic function installation/repeat/CRLF/failed write/concurrent edit, generated code compiles, path page data/script")
