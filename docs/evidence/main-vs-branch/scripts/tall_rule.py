"""Offline test: slot_score neighbours must be seen by the roof lidar (vehicle height)."""
import sys
exec(open("/tmp/claude-1000/s/493598951006/scratchpad/cmp/replay_guard.py").read().split("lows = ")[0])
lows = [m.layers[t] for t in ("/scan_low_front", "/scan_low_rear")]
g = m.layers["/scan"].snapshot(lows, ground_coverage=True)
high = m.layers["/scan"].snapshot(())
o = (cand.x, cand.y, cand.yaw)
def tall_neighbours():
    out = []
    for side in (-1, 1):
        hit = next((off for off in (0.85, 1.65, 2.45, 3.25, 4.05)
                    if high.area(api.transform(api.Point(0.30, side*(fp.parked_half_width+off), 0, 0), o), (-0.58, 0.95, 0.52))[0]), None)
        out.append(hit)
    return out
cur = api.slot_score(g, cand, fp, margin, []) is not None
tn = tall_neighbours()
new = cur and all(h is not None for h in tn)
print(f"  current: {'ACCEPT' if cur else 'reject'}   tall-neighbour rule: {'ACCEPT' if new else 'reject'}   roof-lidar neighbours (left,right): {tn}")
