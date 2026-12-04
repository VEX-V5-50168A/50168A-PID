#!/usr/bin/env python3
"""Verify the handheld layout and refresh the offline preview with --update."""
import argparse
import json
import os
import re
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
PREVIEW = ROOT / "tools/controller_preview.html"
START = '<script id="screens" type="application/json">\n'
END = '\n</script>'

DRIVER = r'''
#include "controller_ui.h"
#include <cassert>
using namespace controller_ui;

void emit(const char* key, Input in, const char* notice = nullptr) {
  for (bool closed : {false, true}) {
    in.closed = closed;
    const Screen screen = render(in, notice);
    printf("%s.%s", key, closed ? "closed" : "open");
    for (const auto& row : screen.rows) {
      assert(std::strlen(row) == columns);
      printf("\t%s", row);
    }
    puts("");
  }
}
int main() {
  printf("%d %d %d %d %d %d\n", close_notice_ms, vision_tuning::pin_target_y, vision_tuning::cup_rim_target_y, vision_tuning::lift_deadband_px, pin_aim::deadband_px, pin_aim::claw_target_x);
  Input in{"BRAKE IDLE", {}, false, false, 42, 37, true, 0, 0, 0, "", 45, CAMERA_PORT};
  emit("idle", in);
  in.drive = "DRIVE"; emit("drive", in);
  in.drive = "COAST"; emit("calibration", in);
  in.drive = "BRAKE"; emit("brake", in);
  in.drive = "BRAKE REC"; in.recorder = "REC starts in 3"; emit("countdown", in);
  in.drive = "DRIVE"; in.recorder = "REC 4.2s / 15"; emit("record", in);
  in.drive = "TIP ASSIST"; in.recorder = ""; in.tip_count = 1; in.pitch = 3; in.roll = -14;
  emit("tip", in);
  in.tip_count = in.pitch = in.roll = 0;
  in.armed = true;
  in.drive = "DRIVE"; emit("pause", in);
  in.drive = "AIM HOT"; emit("driveHot", in);
  in.drive = "AIM LIMIT"; emit("turnLimit", in);
  in.drive = "AIM PREDICT"; in.aim = {"PIN", 0, 95}; emit("liftPredict", in); in.aim = {};
  in.drive = "AIM WAIT"; emit("wait", in);
  in.drive = "AIM NO CAM"; emit("camera", in);
  in.drive = "AIM READ ERR"; emit("readError", in);
  in.drive = "AIM RELOCK"; emit("relock", in);
  in.drive = "AIM NO PIN"; emit("empty", in);
  for (const char* piece : {"PIN", "C+P", "C+P?"}) {
    for (int error : {-80, 0, 80}) {
      in.drive = error < 0 ? "AIM LEFT" : (error > 8 ? "AIM RIGHT" : "AIM CENTER");
      in.aim = {piece, error, std::strcmp(piece, "C+P?") == 0 ? -1 : 120};
      char key[24];
      snprintf(key, sizeof(key), "%s.%s", piece, in.drive + 4);
      emit(key, in);
    }
  }

  // Generate the browser's horizontal scale with the same camera coordinates as the robot.
  for (int x = 0; x <= 2 * pin_aim::image_center_x; ++x) {
    in.aim = {"PIN", x - pin_aim::claw_target_x, 120};
    const Screen target = render(in, nullptr);
    printf("bar\t%d\t%s\n", x, target.rows[2]);
  }
  for (float angle : {-360.5f, -1.0f, 0.0f, 359.6f, 720.0f, float(NAN), float(INFINITY)}) {
    in.heading_deg = angle;
    const Screen sample = render(in, nullptr);
    const char* expected = !std::isfinite(angle) ? "H---" :
        (angle == -1.0f || angle == -360.5f ? "H359" : "H000");
    assert(strstr(sample.rows[0], expected));
  }
  in.heading_deg = 45;
  in.recorder = "REC 4.2s / 15";
  assert(strstr(render(in, nullptr).rows[2], in.recorder));
  in.recorder = "                   "; // The recorder clears its message with padding.
  assert(strchr(render(in, nullptr).rows[2], 'o'));
  in.aim = {};
  in.drive = "AIM NO CAM"; in.camera_port = 21;
  assert(strstr(render(in, nullptr).rows[1], "port 21"));
  assert(strstr(render(in, nullptr).rows[2], "UP Cancel"));
  in.tip_enabled = false;
  assert(strstr(render(in, nullptr).rows[2], "OFF x0"));
  in.tip_enabled = true;
  in.drive = "BRAKE IDLE"; in.armed = false; in.aim = {};
  CloseNotice notice;
  assert(!notice.at(1));
  for (const char* cause : {"GRAB NEAR", "GRAB LOST"}) {
    notice.start(100, cause);
    const char* reason = notice.at(180); // The actuation tick passed between radio writes.
    assert(reason && notice.at(100 + close_notice_ms - 1) && !notice.at(100 + close_notice_ms));
    emit(std::strcmp(cause, "GRAB NEAR") == 0 ? "near" : "lost", in, reason);
    notice.clear();
    assert(!notice.at(180));
  }
}
'''

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--update', action='store_true', help='replace the embedded screens')
    parser.add_argument('--renderer-only', action='store_true', help='check layouts without the optional HTML preview')
    args = parser.parse_args()
    wiring = (ROOT / 'src/robot-config.cpp').read_text()
    port = int(re.search(r'aivision\s+PinCamera\s*\(\s*PORT(\d+)\s*\)', wiring).group(1))
    with tempfile.TemporaryDirectory() as temp:
        exe = Path(temp) / 'controller-ui'
        subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++14', f'-DCAMERA_PORT={port}', '-x', 'c++',
                        '-I', str(ROOT / 'include'), '-o', str(exe), '-'],
                       input='#include <initializer_list>\n' + DRIVER, text=True, check=True)
        timing, *records = subprocess.check_output([exe], text=True).splitlines()
    timing, *alignment = map(int, timing.split())
    frames, bars = {}, []
    for record in records:
        key, *rows = record.split('\t')
        if key == 'bar':
            x, scale = int(rows[0]), rows[1]
            assert len(scale) == 19 and scale[0] == 'L' and scale[-1] == 'R'
            if abs(x - alignment[4]) <= alignment[3]:
                assert scale[9] == '*' and 'o' not in scale
            else:
                assert scale[9] == '|' and (scale.index('o') < 9) == (x < alignment[4])
            if bars and scale == bars[-1][1]:
                bars[-1][0] = x
            else:
                bars.append([x, scale])
            continue
        assert len(rows) == 3 and all(len(row) == 19 and row.isascii() for row in rows)
        frames[key] = [row.rstrip() for row in rows]
    assert bars[0][1].index('o') == 1 and bars[-1] == [320, 'L........|.......oR']
    assert frames['C+P.RIGHT.open'][:2] == ['AIM ON  H045   OPEN', f'C+P X{alignment[4] + 80} Y120']
    assert frames['driveHot.open'][1] == 'Drive hot: steer'
    assert frames['turnLimit.open'][1] == 'Turn limit: steer'
    assert frames['liftPredict.open'][1] == 'Predicting lift up'
    assert frames['near.closed'][1] == 'Auto close: near'
    assert frames['lost.closed'][1] == 'Auto close: lost'
    assert frames['camera.open'][1] == f'Check cam port {port}'
    assert frames['readError.open'][1] == 'Camera read failed'
    assert frames['relock.open'][1] == 'Reacquiring Pin'
    assert frames['tip.closed'][2] == 'ON x1 P+3 R-14'
    assert frames['countdown.open'][2] == 'REC starts in 3'

    if args.renderer_only:
        print(f'PASS: {len(frames)} controller layouts, notice expiry and recorder priority (renderer only)')
        return

    html = PREVIEW.read_text()
    prefix, old = html.split(START)
    block, suffix = old.split(END, 1)
    data = {'noticeMs': timing, 'alignment': alignment, 'bars': bars, 'frames': frames}
    if args.update:
        # One layout per line keeps screen changes easy to review.
        entries = [f'    {json.dumps(k)}: {json.dumps(v)}' for k, v in frames.items()]
        block = '{\n  "noticeMs": %s,\n  "alignment": %s,\n  "bars": %s,\n  "frames": {\n%s\n  }\n}' % (timing, json.dumps(alignment), json.dumps(bars), ',\n'.join(entries))
        PREVIEW.write_text(prefix + START + block + END + suffix)
    else:
        assert json.loads(block) == data, 'Preview is stale. Run this script with --update.'
    print(f'PASS: {len(frames)} controller layouts, notice expiry and recorder priority')

if __name__ == '__main__':
    main()
