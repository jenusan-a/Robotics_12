"""Compare the full evaluator report using embedded versus recorded poses."""
import argparse
import json
from pathlib import Path

from .. import PROJECT_ROOT
from .evaluate_run import evaluate


def compare(run, project, ground_truth=None):
    ground_truth = ground_truth or run/'ground_truth.csv'
    if not Path(ground_truth).is_file():raise ValueError('A recorded ground-truth file is required')
    embedded = evaluate(run,project,embedded_truth=True)
    recorded = evaluate(run,project,ground_truth=ground_truth)
    mismatches = {key:dict(embedded=embedded.get(key),recorded=recorded.get(key),
                           embedded_present=key in embedded,recorded_present=key in recorded)
                  for key in embedded.keys() | recorded.keys()
                  if key not in embedded or key not in recorded or embedded[key] != recorded[key]}
    return dict(identical=not mismatches,compared_fields=len(embedded),mismatches=mismatches,
                embedded_report=embedded,recorded_report=recorded)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory',type=Path)
    parser.add_argument('--ground-truth',type=Path)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    sidecar = args.ground_truth or args.run_directory/'ground_truth.csv'
    if not sidecar.is_file():parser.error('A recorded ground-truth file is required')
    result = compare(args.run_directory,PROJECT_ROOT,sidecar)
    text = json.dumps(result,indent=2)+'\n'
    if args.output:args.output.write_text(text,encoding='utf-8')
    print(text)
    if not result['identical']:parser.exit(1,'Recorded and embedded evaluator reports differ.\n')


if __name__ == '__main__':main()
