#!/usr/bin/env python3
"""Install, inspect or remove this Mac user's automatic Brain recording receiver."""
import argparse
import os
from pathlib import Path
import plistlib
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
LABEL = "local.50168a.recorder"
AGENT = Path.home() / "Library/LaunchAgents" / f"{LABEL}.plist"
DOMAIN = f"gui/{os.getuid()}"


def configuration():
    return {
        "Label": LABEL,
        "ProgramArguments": [
            str(Path(sys.executable).resolve()), "-B", "-u",
            str(ROOT / "tools/rec_receive.py"), "--watch", "--out", str(ROOT / "recordings"),
        ],
        "WorkingDirectory": str(ROOT),
        "RunAtLoad": True,
        "KeepAlive": True,
        "ThrottleInterval": 10,
        "StandardOutPath": str(ROOT / "build/rec-receiver.log"),
        "StandardErrorPath": str(ROOT / "build/rec-receiver.log"),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("install", "status", "uninstall"))
    args = parser.parse_args()
    if sys.platform != "darwin":
        parser.error("Automatic startup uses macOS launchd.")
    if args.action == "status":
        result = subprocess.run(["launchctl", "print", f"{DOMAIN}/{LABEL}"], capture_output=True, text=True)
        if result.returncode:
            sys.exit("The automatic receiver is not loaded.")
        print(result.stdout)
        return
    if args.action == "uninstall":
        subprocess.run(["launchctl", "bootout", f"{DOMAIN}/{LABEL}"], capture_output=True)
        AGENT.unlink(missing_ok=True)
        print("Automatic recording receiver removed.")
        return

    (ROOT / "build").mkdir(exist_ok=True)
    AGENT.parent.mkdir(parents=True, exist_ok=True)
    config = plistlib.dumps(configuration())
    temporary = AGENT.with_suffix(".plist.tmp")
    temporary.write_bytes(config)
    temporary.chmod(0o600)
    temporary.replace(AGENT)
    subprocess.run(["plutil", "-lint", str(AGENT)], check=True)
    subprocess.run(["launchctl", "bootout", f"{DOMAIN}/{LABEL}"], capture_output=True)
    subprocess.run(["launchctl", "bootstrap", DOMAIN, str(AGENT)], check=True)
    print(f"Automatic recording receiver installed for this Mac user. Files go to {ROOT / 'recordings'}.")
    print(f"Log: {ROOT / 'build/rec-receiver.log'}")


if __name__ == "__main__":
    main()
