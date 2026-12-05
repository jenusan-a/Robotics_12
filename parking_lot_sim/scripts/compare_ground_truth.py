"""Compare the full evaluator report using embedded versus independent poses."""
import argparse
import json
from pathlib import Path

from evaluate_run import evaluate


def compare(run, project, ground_truth=None):
    ground_truth = ground_truth or run/'ground_truth.csv'
    if not Path(ground_truth).is_file():raise ValueError('An independent ground-truth file is required')
    legacy = evaluate(run,project,legacy_truth=True)
    recorded = evaluate(run,project,ground_truth=ground_truth)
    mismatches = {key:dict(legacy=legacy.get(key),independent=recorded.get(key),
                           legacy_present=key in legacy,independent_present=key in recorded)
                  for key in legacy.keys() | recorded.keys()
                  if key not in legacy or key not in recorded or legacy[key] != recorded[key]}
    return dict(identical=not mismatches,compared_fields=len(legacy),mismatches=mismatches,
                legacy_report=legacy,independent_report=recorded)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory',type=Path)
    parser.add_argument('--ground-truth',type=Path)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    sidecar = args.ground_truth or args.run_directory/'ground_truth.csv'
    if not sidecar.is_file():parser.error('An independent ground-truth file is required')
    result = compare(args.run_directory,Path(__file__).resolve().parents[1],sidecar)
    text = json.dumps(result,indent=2)+'\n'
    if args.output:args.output.write_text(text,encoding='utf-8')
    print(text)
    if not result['identical']:parser.exit(1,'Independent and legacy evaluator reports differ.\n')


if __name__ == '__main__':main()
