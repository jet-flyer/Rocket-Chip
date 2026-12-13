#!/usr/bin/env python3
"""Two-board radio-link bench CLI entry point (SESSION_CHECKLIST 6a).

Implementation split into scripts/radio_link_bench/ in Step 4.8b.
"""
from __future__ import annotations

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from radio_link_bench import *  # noqa: F403, E402
from radio_link_bench import main  # noqa: E402


if __name__ == "__main__":
    sys.exit(main())
