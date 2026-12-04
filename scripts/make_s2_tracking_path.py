"""Build the known-scene tracking fixture independently of the future planner."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from parking_system.wp6_control.demo_path import generate_s2

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--radius',type=float,default=4.2)
    args = parser.parse_args()
    document = generate_s2(ROOT,args.radius)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(document,indent=2))
    print(f'Wrote {args.output}; radius={args.radius} m; static sweep audit passed')
