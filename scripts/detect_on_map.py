"""Jen's detector and assessment on the ideal lot_map and on the reconstructed map, side by side.

Run: python3 scripts/detect_on_map.py   (also runs the mapping demo)
detect() and assess() are Jen's, unchanged, with config/bay_assessment.json.
"""
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"scripts")]
from parking_system.common.geometry import Vehicle
from parking_system.wp2_space_assessment.assessment import assess
from parking_system.wp2_space_assessment.detect import detect
import mapping_demo

CFG = json.loads((ROOT/"config/bay_assessment.json").read_text())
DETECT_POSE = (-4.0, mapping_demo.AISLE_Y, 0.0)   # S2 4 m ahead; see the sweep for other poses
SWEEP_X = [x/2 for x in range(-12, 1)]
AISLE_YAW = 0.0
PICTURE = ROOT/"docs/detect_s2.png"


def run(grid, vehicle):
    bays = detect(grid, DETECT_POSE, AISLE_YAW, vehicle, CFG)
    for bay in bays:
        assess(grid, bay, vehicle, CFG)
    return sorted(bays, key=lambda b: (b.side, b.mouth[0]))


def s2_of(bays, sx):
    return next((b for b in bays if b.side == -1 and abs(b.mouth[0] - sx) < 1.0), None)


def fmt(pose):
    return "-" if pose is None else f"({pose[0]:6.2f}, {pose[1]:6.2f}, {pose[2]:5.2f})"


def main():
    mapper, rec, ref, poses = mapping_demo.main()
    vehicle = Vehicle.load()
    results = {"ideal lot_map": run(ref, vehicle), "reconstructed": run(rec, vehicle)}
    sx, sy = mapping_demo.S2["center_m"]
    print(f"\ndetect() at rear axle {fmt(DETECT_POSE)}, aisle yaw {AISLE_YAW}; S2 centre ({sx:.2f}, {sy:.2f})")
    print(f"{'map':15s} {'side':>4s} {'mouth x':>8s} {'width':>6s} {'depth':>6s}  {'goal (x, y, yaw)':24s} decision")
    for name, bays in results.items():
        if not bays:
            print(f"{name:15s} no bays found")
        for b in bays:
            tag = "  <- S2" if b is s2_of(bays, sx) else ""
            print(f"{name:15s} {b.side:4d} {b.mouth[0]:8.2f} {b.width:6.2f} {b.depth:6.2f}  "
                  f"{fmt(b.goal):24s} {b.decision.value}{tag}")
    for name, bays in results.items():
        if s2_of(bays, sx):
            print(f"\n{name} S2 detail: {s2_of(bays, sx).detail}")

    print("\nS2 decision for other detection poses (rear axle x, same y and settings):")
    for x in SWEEP_X:
        row = []
        for grid in (ref, rec):
            bays = detect(grid, (x, DETECT_POSE[1], 0.0), AISLE_YAW, vehicle, CFG)
            for b in bays:
                assess(grid, b, vehicle, CFG)
            b = s2_of(bays, sx)
            row.append("not found" if b is None else b.decision.value)
        print(f"  x = {x:5.1f}   ideal: {row[0]:10s}  reconstructed: {row[1]}")
    marks = [("ideal", "tab:green", (ref, b.goal)) for b in results["ideal lot_map"] if b.goal]
    marks += [("rebuilt", "tab:red", (rec, b.goal)) for b in results["reconstructed"] if b.goal]
    mapping_demo.picture(rec, ref, poses, PICTURE, marks)
    print(f"Picture with goal poses: {PICTURE.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
