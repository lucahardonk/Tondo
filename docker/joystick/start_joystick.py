#!/usr/bin/env python3
"""Container entry point for the bind-mounted joystick supervisor."""

from pathlib import Path
import sys

# Always prefer the reviewed bind-mounted copy over an installed old version.
sys.path.insert(0, str(Path(__file__).resolve().parent))

from joy_supervisor import main


if __name__ == '__main__':
    raise SystemExit(main())
