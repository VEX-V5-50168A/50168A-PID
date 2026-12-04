#!/usr/bin/env python3
"""Turn a recorded driver run (rec_NNN.csv from the Brain's SD card) into auton code.

    python3 tools/rec_to_auton.py /Volumes/SDCARD/rec_003.csv
    python3 tools/rec_to_auton.py recordings/rec_001.csv --install

Prints one C++ function. --install writes that function into src/autons.cpp for the Override entry.

How the run is cut into steps:
  * Every action (pneumatics and lift) and every change between driving forward and backward
    ends a drive, so the action happens at the place where you did it.
  * Between those places the driven path is reduced to as few points as possible while staying
    within --tolerance inches of where you actually drove. Each segment becomes a drive_distance(distance, heading).
  * A turn_to_angle() is added when the robot has to face a new direction first.
The replay does not copy your speed: each motion runs as fast as its PID settings allow.
"""
import argparse
import csv
import math
import os
import re
import stat
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

STILL_TRAVEL_IN = 0.3     # Less travel than this within the still window counts as standing still.
STILL_WINDOW_MS = 140
REVERSAL_IN = 1.0         # Travel the other way before it counts as a change of direction.
MIN_DRIVE_IN = 1.0        # Shorter moves between two actions are dropped.
TURN_FIRST_DEG = 10       # Starting from rest: turn in place first when the point is further off than this.
CURVE_TURN_DEG = 45       # Already rolling along a curve: only stop to turn for a corner sharper than this.
SHORT_DRIVE_IN = 3.0      # Shorter moves never get a turn first; heading PID corrects on the way.
FIX_HEADING_DEG = 8       # Re-aim before an action when the recorded heading differs by more than this.
MIN_WAIT_MS = 150
LIFT_REVERSAL_DEG = 2.0   # The lift must come back this far from a peak before it counts as turning around,
                          # and a hold may wobble or sag this much and still count as holding.
LIFT_STILL_DEG = 0.5      # Changes smaller than this count as the lift standing still.
LIFT_MIN_MOVE_DEG = 5.0   # Smaller changes on their own are not a move; they add up until they are.
LIFT_SETTLE_DEG = 1.0     # A small settle or nudge right after a move moves that move's target if it is this big.
LIFT_END_DEG = 3.0        # Where the lift ends up more than this far from the last target, one more move follows.
LIFT_GAP_MS = 300         # Holding at least this long ends one lift move, even without turning around.
LIFT_OVERSHOOT_DEG = 8.0  # A turn back of at most this much, and at most a third of the move before it,
                          # straight after that move with no hold in between, is an overshoot settling back.


def wrap180(angle):
    return (angle + 180) % 360 - 180


def bearing(start, end):
    """Direction from start to end: 0 = +y (forward at the start), clockwise-positive, like the IMU."""
    return math.degrees(math.atan2(end[0] - start[0], end[1] - start[1]))


def load(path):
    rows = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            rows.append({key: float(value) for key, value in row.items()})
    if len(rows) < 2:
        sys.exit(f"{path}: no samples to convert")
    return rows


def simplify(points, tolerance):
    """Ramer-Douglas-Peucker: indices of the points to keep."""
    keep = [0, len(points) - 1]
    stack = [(0, len(points) - 1)]
    while stack:
        first, last = stack.pop()
        (x1, y1), (x2, y2) = points[first], points[last]
        length = math.hypot(x2 - x1, y2 - y1)
        worst, worst_distance = -1, tolerance
        for i in range(first + 1, last):
            x, y = points[i]
            if length < 1e-9:
                distance = math.hypot(x - x1, y - y1)
            else:
                distance = abs((x2 - x1) * (y1 - y) - (x1 - x) * (y2 - y1)) / length
            if distance > worst_distance:
                worst, worst_distance = i, distance
        if worst >= 0:
            keep.append(worst)
            stack += [(first, worst), (worst, last)]
    return sorted(keep)


def reversals(travel):
    """Indices where the robot changed between driving forward and backward."""
    pivots, direction, extreme = [], 0, 0
    for i in range(1, len(travel)):
        if direction == 0:
            if abs(travel[i] - travel[0]) >= REVERSAL_IN:
                direction = 1 if travel[i] > travel[0] else -1
                extreme = i
        elif (travel[i] - travel[extreme]) * direction > 0:
            extreme = i
        elif (travel[extreme] - travel[i]) * direction >= REVERSAL_IN:
            pivots.append(extreme)
            direction, extreme = -direction, i
    return pivots


class Run:
    def __init__(self, rows):
        self.rows = rows
        self.n = len(rows)
        self.t = [r["t_ms"] for r in rows]
        self.xy = [(r["x_in"], r["y_in"]) for r in rows]
        self.heading = [r["heading_deg"] for r in rows]
        self.travel = [(r["left_in"] + r["right_in"]) / 2 for r in rows]
        self.lift = [r["lift_deg"] for r in rows]

    def index_at(self, time_ms):
        """First sample at or after time_ms (clamped to the run)."""
        for i, t in enumerate(self.t):
            if t >= time_ms:
                return i
        return self.n - 1

    def still(self, i):
        """The robot is not driving around sample i (it may be turning in place)."""
        a = self.index_at(self.t[i] - STILL_WINDOW_MS)
        b = self.index_at(self.t[i] + STILL_WINDOW_MS)
        window = self.travel[a:b + 1]
        return max(window) - min(window) < STILL_TRAVEL_IN

    def motion_resumes(self, i):
        """First sample after i where the robot drives or turns away, or the last sample."""
        for j in range(i + 1, self.n):
            if (abs(self.travel[j] - self.travel[i]) > STILL_TRAVEL_IN or
                    abs(wrap180(self.heading[j] - self.heading[i])) > 3):
                return j
        return self.n - 1

    def holds(self):
        """(first, last, level) for each stretch of at least LIFT_GAP_MS where the lift holds still.

        Holding allows a wobble or sag of up to LIFT_REVERSAL_DEG overall. first and last are trimmed to the
        samples within half of that of the hold's median, so the end of a move into the hold is not swallowed.
        """
        lift, n, found, i = self.lift, self.n, [], 0
        while i < n:
            j, low, high = i, lift[i], lift[i]
            while j + 1 < n and max(high, lift[j + 1]) - min(low, lift[j + 1]) < LIFT_REVERSAL_DEG:
                j += 1
                low, high = min(low, lift[j]), max(high, lift[j])
            if self.t[j] - self.t[i] >= LIFT_GAP_MS:
                level = sorted(lift[i:j + 1])[(j - i) // 2]
                near = [k for k in range(i, j + 1) if abs(lift[k] - level) <= LIFT_REVERSAL_DEG / 2]
                found.append((near[0], near[-1], level))
                i = j + 1
            else:
                i += 1
        return found

    def lift_moves(self):
        """(start index, end index, target angle) for each lift move.

        Cut points are turning points (up then down, or down then up) and both ends of every hold. Going from
        one cut point to the next, a change of LIFT_MIN_MOVE_DEG or more is a move; a smaller change is kept
        and adds up with the next ones, so taps and slow pieces are not lost. A small change right after a move
        that ends in a hold (an overshoot settling back, a fine nudge) moves that move's target instead.
        """
        lift, n = self.lift, self.n
        level_at = {0: lift[0], n - 1: lift[n - 1]}
        for first, last, level in self.holds():
            level_at[first] = level_at[last] = level
        keys = set(level_at)
        direction, peak = 0, 0
        for i in range(1, n):
            if direction == 0:
                if abs(lift[i] - lift[0]) >= LIFT_REVERSAL_DEG:
                    direction = 1 if lift[i] > lift[0] else -1
                    peak = i
            elif (lift[i] - lift[peak]) * direction > 0:
                peak = i
            elif (lift[peak] - lift[i]) * direction >= LIFT_REVERSAL_DEG:
                keys.add(peak)
                direction, peak = -direction, i
        keys = sorted(keys)
        level = lambda k: level_at.get(k, lift[k])

        def span(a, b):
            """Where the lift really left level(a) and first reached level(b)."""
            start = max(i for i in range(a, b + 1) if abs(lift[i] - level(a)) <= LIFT_STILL_DEG * 2)
            end = min((i for i in range(start, b + 1) if abs(lift[i] - level(b)) <= LIFT_STILL_DEG * 2), default=b)
            return start, end

        moves = []         # [start, end, level reached, start level, ended at a turn rather than in a hold]
        anchor = keys[0]   # Where the replayed lift was last sent; small changes add up from here.
        settled = False    # The last move just ended at the anchor (so a small change there adjusts it).
        for b in keys[1:]:
            change = level(b) - level(anchor)
            if abs(change) >= LIFT_MIN_MOVE_DEG:
                start, end = span(anchor, b)
                previous = moves[-1] if moves else None
                # previous[4]: the last move ended at a turning point, which is the anchor (no hold since).
                if (previous and previous[4] and
                        (previous[2] - previous[3]) * change < 0 and abs(change) <= LIFT_OVERSHOOT_DEG and
                        abs(change) <= abs(previous[2] - previous[3]) / 3):
                    # Overshoot settling back: one move to where the lift came to rest, not two.
                    previous[1], previous[2], previous[4] = end, level(b), b not in level_at
                else:
                    moves.append([start, end, level(b), level(anchor), b not in level_at])
                anchor, settled = b, True
            elif settled and b in level_at and abs(change) >= LIFT_SETTLE_DEG:
                moves[-1][1], moves[-1][2], moves[-1][4] = span(anchor, b)[1], level(b), False
                anchor = b
        if abs(level(keys[-1]) - level(anchor)) > LIFT_END_DEG:
            start, end = span(anchor, keys[-1])
            moves.append([start, end, level(keys[-1]), level(anchor), False])

        result = []
        for start, end, reached, _, _ in moves:
            # dr4b_move_to() keeps targets at 0 or above; a reading below 0 means "all the way down".
            target = 0 if reached < 3 else round(reached)
            if result and result[-1][2] == target:
                result[-1] = (result[-1][0], end, target)  # Same target twice in a row: one longer move.
            else:
                result.append((start, end, target))
        return result


def convert(rows, name, tolerance, source):
    run = Run(rows)
    # Items: (kind, code, comment). kind: motion, instant (returns at once), blocking, note.
    items = []
    actions = {}  # sample index -> list of (code, comment, lift end index or None)

    def add_action(index, code, comment="", lift_end=None):
        actions.setdefault(index, []).append((code, comment, lift_end))

    first = rows[0]
    for column, device in (("grab", "Grab"), ("rotate", "Rotate")):
        if first[column]:
            add_action(0, f"{device}.set(true);", "already on when the run started")
        for i in range(1, run.n):
            if rows[i][column] != rows[i - 1][column]:
                add_action(i, f"{device}.set({'true' if rows[i][column] else 'false'});")
    if run.lift[0] > LIFT_MIN_MOVE_DEG:
        add_action(0, f"dr4b_move_to({round(run.lift[0])});", "lift was already up when the run started")
    for a, b, target in run.lift_moves():
        add_action(a, target, f"lift took {(run.t[b] - run.t[a]) / 1000:.1f} s when recorded", b)

    splits = sorted({0, run.n - 1} | set(reversals(run.travel)) | set(actions))
    position = run.xy[0]
    facing = run.heading[0]  # Where the replayed robot points after the commands so far.

    def turn_to(angle, comment=""):
        nonlocal facing
        items.append(("motion", f"chassis.turn_to_angle({round(angle) % 360});", comment))
        facing = angle

    def drive(a, b):
        nonlocal position, facing
        net = run.travel[b] - run.travel[a]
        if abs(net) < MIN_DRIVE_IN and math.dist(position, run.xy[b]) < MIN_DRIVE_IN:
            return
        kept = simplify(run.xy[a:b + 1], tolerance)
        from_rest = run.still(a)
        segment_start = a
        for k in kept[1:]:
            end = a + k
            distance = run.travel[end] - run.travel[segment_start]
            length = abs(distance)
            if length < MIN_DRIVE_IN / 2:
                continue
            # Encoder distance, IMU heading. Weight by translation so an in-place
            # turn at either end does not bias the heading of the straight leg.
            sx = sy = 0.0
            for j in range(segment_start + 1, end + 1):
                weight = abs(run.travel[j] - run.travel[j - 1])
                mid = run.heading[j - 1] + wrap180(run.heading[j] - run.heading[j - 1]) / 2
                sx += weight * math.sin(math.radians(mid))
                sy += weight * math.cos(math.radians(mid))
            aim = math.degrees(math.atan2(sx, sy)) if math.hypot(sx, sy) > 1e-9 else facing
            aim = round(aim) % 360
            arrived = end
            while arrived > segment_start and abs(run.travel[arrived - 1] - run.travel[end]) < 0.05:
                arrived -= 1
            limit = TURN_FIRST_DEG if from_rest else CURVE_TURN_DEG
            if length >= SHORT_DRIVE_IN and abs(wrap180(aim - facing)) > limit:
                turn_to(aim)
            from_rest = False
            items.append(("motion", f"chassis.drive_distance({distance:.1f}, {aim});",
                          f"{'back' if distance < 0 else 'forward'} {length:.1f} in, "
                          f"reached at {run.t[arrived] / 1000:.1f} s"))
            position, facing = run.xy[end], aim
            segment_start = end

    pending_lift = None

    def finish_lift():
        nonlocal pending_lift
        if pending_lift is not None:
            items.append(("blocking", f"if (!dr4b_wait_for({pending_lift})) {{ chassis.drive_stop(hold); return; }}",
                          "finish previous lift move; abort route if it cannot arrive"))
            pending_lift = None

    previous = 0
    for index in splits:
        drive(previous, index)
        previous = index
        here = actions.get(index, [])
        last = index == run.n - 1
        standing = run.still(index)
        # A claw action just before restarting can look "moving" in a centered
        # window. Also inspect the preceding window so its dwell is not lost.
        before = run.index_at(run.t[index] - STILL_WINDOW_MS)
        pneumatic = any(isinstance(code, str) and code.startswith(("Grab.set(", "Rotate.set("))
                        for code, _, _ in here)
        if pneumatic and run.t[index] - run.t[before] >= STILL_WINDOW_MS:
            history = run.travel[before:index + 1]
            standing = standing or max(history) - min(history) < STILL_TRAVEL_IN
        if pneumatic and standing:
            finish_lift()  # Do not release a held object while the pending lift is still travelling.
        needs_turn = (here or last) and standing and abs(wrap180(run.heading[index] - facing)) > FIX_HEADING_DEG
        # Start a lift that overlapped a recorded turn before that blocking turn.
        concurrent = [(code, comment, end) for code, comment, end in here
                      if end is not None and run.motion_resumes(index) < end]
        for code, comment, end in concurrent:
            finish_lift()
            items.append(("instant", f"dr4b_move_to({code}, 100, false);", comment + "; overlaps chassis motion"))
            pending_lift = code
        here = [action for action in here if action not in concurrent]
        if needs_turn:
            turn_to(run.heading[index], "heading at recorded action" if actions.get(index) else "final heading")
        pause_from = index
        for code, comment, lift_end in here:
            if lift_end is None:
                items.append(("instant", code, comment))
                continue
            finish_lift()
            # A lift move made while standing still is waited for; one made while driving is not.
            waits = standing and run.motion_resumes(index) >= lift_end
            if waits:
                items.append(("blocking", f"dr4b_move_to({code});", comment))
                pause_from = max(pause_from, lift_end)
            else:
                items.append(("instant", f"dr4b_move_to({code}, 100, false);",
                              comment + "; overlaps chassis motion"))
                pending_lift = code
        if here and standing and not last:
            # A split exactly where a blocking lift move ended (the next move starting at once) ends the pause.
            following = [s for s in splits if s > index and s >= pause_from]
            resume = min(run.motion_resumes(pause_from), following[0] if following else run.n - 1)
            pause = run.t[resume] - run.t[pause_from]
            if any(isinstance(code, str) and code.startswith(("Grab.set(", "Rotate.set("))
                   for code, _, _ in here):
                pause = max(pause, 300)  # Mechanical dwell, not a sensor-confirmed completion.
            if pause >= MIN_WAIT_MS:
                items.append(("blocking", f"wait({int(round(pause / 50) * 50)}, msec);", "pause you made here"))

    finish_lift()

    while items and items[-1][1].startswith("wait("):
        items.pop()  # Nothing follows, so there is nothing to wait for.

    # A finished motion leaves the motors on its last small output. Stop them unless another motion
    # takes over right away (instant actions in between do not count).
    lines = []
    for i, (kind, code, comment) in enumerate(items):
        lines.append((code, comment))
        if kind != "motion":
            continue
        rest = [k for k, _, _ in items[i + 1:] if k != "instant"]
        if not rest or rest[0] != "motion":
            lines.append(("chassis.drive_stop(hold);", ""))

    motions = sum(1 for kind, _, _ in items if kind == "motion")
    width = min(70, max((len(code) for code, _ in lines), default=0))
    out = [
        f"// Generated by tools/rec_to_auton.py from {source}: "
        f"{run.t[-1] / 1000:.1f} s recorded, {motions} motions, {len(items) - motions} other steps.",
        "// Place the robot exactly where and how it stood when A was pressed: that spot is (0, 0), heading 0.",
        "// Distances are encoder inches (negative = reverse); headings come from the IMU.",
        "// Angles are degrees, clockwise-positive. wait() lines are pauses you made after an action;",
        "// Replay timing differs from the recording; curves are approximated by straight segments.",
        "// Stopped pneumatic actions allow at least 300 ms; verify the actual mechanism on the robot.",
        "// Pending lift moves are checked before another lift target and before the route ends.",
        f"void {name}() {{",
    ]
    for code, comment in lines:
        out.append(f"  {code.ljust(width)}  // {comment}" if comment else f"  {code}")
    if not lines:
        out.append("  // The robot did not move and nothing was switched during this run.")
    out.append("}")
    return "\n".join(out) + "\n"


def mask_cpp(source):
    # Ignore braces and function signatures inside comments, strings and character literals.
    literals = re.compile(
        r'//[^\r\n]*|/\*.*?\*/|R"([^ ()\\\t\r\n]{0,16})\(.*?\)\1"|'
        r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'', re.DOTALL)
    return literals.sub(lambda match: re.sub(r"[^\r\n]", " ", match.group()), source)


def install(generated, name, path, allow_new=False):
    """Replace one existing function, preserving the rest of the source file."""
    path = path.resolve()
    original = path.read_bytes()
    source = original.decode("utf-8")
    masked = mask_cpp(source)
    definitions = list(re.finditer(
        rf"(?m)^[ \t]*void\s+{re.escape(name)}\s*\(\s*(?:void\s*)?\)\s*\{{", masked))
    if (not definitions and allow_new and re.fullmatch(r"[A-Za-z_]\w*_auton", name)
            and not re.search(rf"\b{re.escape(name)}\b", masked)):
        source += "\r\n" if "\r\n" in source else "\n"
        start = end = len(source)
    else:
        if len(definitions) != 1:
            raise ValueError(f"{path}: expected exactly one definition of void {name}(), found {len(definitions)}")
        definition = definitions[0]
        start = definition.start()
        depth = 1
        for brace in re.finditer(r"[{}]", masked[definition.end():]):
            depth += 1 if brace.group() == "{" else -1
            if depth == 0:
                end = definition.end() + brace.end()
                break
        else:
            raise ValueError(f"{path}: closing brace missing for {name}()")

    signature = f"void {name}() {{\n"
    preamble, body = generated.split(signature, 1)
    # Keep the generated notes inside the function so repeated installs replace them together.
    replacement = signature + "".join(f"  {line}\n" for line in preamble.splitlines()) + body.rstrip("\n")
    if "\r\n" in source:
        replacement = replacement.replace("\n", "\r\n")
    updated = (source[:start] + replacement + source[end:]).encode("utf-8")
    if updated == original:
        return

    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, prefix=f".{path.name}.", suffix=".tmp", delete=False) as handle:
            temporary = Path(handle.name)
            os.fchmod(handle.fileno(), stat.S_IMODE(path.stat().st_mode))
            handle.write(updated)
            handle.flush()
            os.fsync(handle.fileno())
        if path.read_bytes() != original:
            raise OSError(f"{path} changed during generation. Run the command again to use the latest source.")
        os.replace(temporary, path)
    finally:
        if temporary:
            temporary.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description="Turn a recorded driver run into auton code.")
    parser.add_argument("csv", type=Path, help="rec_NNN.csv copied from the Brain's SD card")
    parser.add_argument("--name", help="name of the generated function")
    parser.add_argument("--tolerance", type=float, default=1.5,
                        help="how far (inches) the simplified path may stray from the driven one; "
                             "smaller keeps more points (default 1.5)")
    parser.add_argument("--install", nargs="?", const=ROOT / "src/autons.cpp", type=Path, metavar="CPP_FILE",
                        help="write the generated function into the project (default: src/autons.cpp)")
    args = parser.parse_args()
    try:
        name = args.name or "override_auton"
        generated = convert(load(args.csv), name, args.tolerance, args.csv.name)
        if args.install:
            install(generated, name, args.install, allow_new=args.name is not None)
            print(f"Installed {name}() from {args.csv.resolve()} into {args.install.resolve()}.")
            print("Rebuild and download the robot program to use the updated route.")
        else:
            sys.stdout.write(generated)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
