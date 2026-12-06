#!/usr/bin/env python3
"""Entry point; the implementation is parking_system/integration/ground_truth_recorder.py."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.integration.ground_truth_recorder import main  # noqa: E402

if __name__ == "__main__":
    main()
