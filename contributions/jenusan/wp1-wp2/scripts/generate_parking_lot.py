#!/usr/bin/env python3
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp1_simulation.generate_lot import generate

if __name__ == "__main__":
    generate()
