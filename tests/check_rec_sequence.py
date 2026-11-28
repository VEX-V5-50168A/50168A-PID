#!/usr/bin/env python3
"""Regression checks for actuator sequencing, independent of a connected robot."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import rec_to_auton as rec
import rec_plot


def row(t, lift=0, heading=0, travel=0, grab=0):
    return dict(t_ms=t, x_in=0, y_in=travel, heading_deg=heading,
                left_in=travel, right_in=travel, lift_deg=lift,
                grab=grab, rotate=0)

# Inject detected lift spans to exercise scheduling independently of segmentation.
from unittest.mock import patch
rows = [row(t, heading=min(t / 10, 90), travel=max(0, (t-900)/100))
        for t in range(0, 1600, 10)]
with patch.object(rec.Run, 'lift_moves', return_value=[(10, 100, 50), (110, 140, 0)]):
    code = rec.convert(rows, 'test', 1.5, 'synthetic.csv')
first = code.index('dr4b_move_to(50, 100, false)')
check = code.index('dr4b_wait_for(50)')
second = code.index('dr4b_move_to(0')
assert first < check < second, code
assert code.index('dr4b_wait_for(0)') > second, code
assert 'return;' in code[check:second], code
# A detected simultaneous lift/turn must start the lift before the blocking turn.
assert first < code.index('chassis.turn_to_angle'), code
assert 'drive_to_point' not in code

# A short stopped claw release gets mechanical dwell, and an explicit drive stop precedes it.
rows = [row(t, travel=min(t/100, 5) if t<900 else 5+(t-900)/100,
            grab=int(t<850)) for t in range(0, 1500, 10)]
code = rec.convert(rows, 'test', 1.5, 'claw.csv')
release = code.index('Grab.set(false)')
assert 'chassis.drive_stop(hold);' in code[:release], code
assert 'wait(300, msec);' in code[release:], code

# Archived recordings can include removed mechanisms. Their transitions must not split
# a drive or appear in the generated code or action plot for the current robot.
for sample in rows:
    sample['rotate'] = int(500 <= sample['t_ms'] < 1000)
legacy = [dict(sample, flippy=int(sample['t_ms'] < 300), intake_pct=86 if sample['t_ms'] < 700 else 0)
          for sample in rows]
code = rec.convert(rows, 'test', 1.5, 'claw.csv')
assert 'Rotate.set(true)' in code and 'Rotate.set(false)' in code, code
assert rec.convert(legacy, 'test', 1.5, 'claw.csv') == code
assert rec_plot.events(rec.Run(legacy), legacy) == rec_plot.events(rec.Run(rows), rows)
print('PASS: pending lift completion/timeout guards, turn overlap, final lift wait, stopped claw dwell, legacy mechanism data')
