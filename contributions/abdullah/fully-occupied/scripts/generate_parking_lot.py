#!/usr/bin/env python3
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp1_simulation.generate_lot import generate

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Rebuild a parking world and its evaluation geometry.")
    parser.add_argument("--fully-occupied", action="store_true", help="fill all rows and leave the aisle clear")
    generate(fully_occupied=parser.parse_args().fully_occupied)
