# Batch runs

`scripts/run_batch.py` runs parking scenarios headless, one after another, and scores each run against
the scenario's expected outcome. It needs the same ROS 2 Jazzy setup as `run_autonomous.sh`. Run it from
`parking_lot_sim/`. The code is in `parking_system/integration/batch_runner.py`.

```bash
python3 scripts/run_batch.py --scenarios S1 S2 S3 S4 S5 S6 overview --repeat 3 --timeout 1200
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--scenarios` | `overview S1` | Cases to run, in order: `overview` (exploration from the entrance), `S1`–`S6` and the gap-width boundary cases `GW-2`, `GW-1`, `GW+1`, `GW+2`, `GE-1`, `GE+1` ([BOUNDARY_CASES.md](BOUNDARY_CASES.md)) |
| `--repeat` | `1` | Rounds through the scenario list |
| `--timeout` | `900` | Wall-clock seconds allowed per run. Set it above the mission's own limit (`mission_timeout_s` in `config/parking.json`, in simulated seconds) divided by the real-time factor, so the mission ends a run itself |
| `--output` | `results/batch` | Folder that receives one `batch-*` folder per call |

Each run calls `run_autonomous.sh gui:=false rviz:=false scenario:=<case> output_root:=<run>/mission` in its
own process group. The runner waits for the mission's `result.json`, the launcher exiting, or the
wall-clock limit, then stops the whole group (SIGINT, then SIGTERM, then SIGKILL) and moves on.

## Outputs

```
results/batch/batch-XXXXXXXX/
  summary.json            every outcome.json, in run order
  summary.csv             one row per run
  01-S1/
    command.txt           the launch command
    launch.log            launcher output
    mission/<stamp>/      the mission's run folder: run.csv, decisions.jsonl, result.json, parking_map.*
    outcome.json          status, verdict and timings for this run
    evaluation.json       the evaluator report, or evaluation.log when it could not run
```

`outcome.json` and `summary.csv` hold: `scenario`, `expected` (`park` or `not_park`), `status`, `reason`,
`verdict`, `parked_in_bay`, `contact_free`, `mission_status` and `mission_sim_s` from `result.json`,
`outcome_wall_s` (wall time until the outcome was known), `elapsed_wall_s` (including shutdown), and the
tested `git_commit` with `git_tracked_changes`.

## Statuses

| Status | Meaning |
| --- | --- |
| `parked` | The mission reported a verified park |
| `failed` | The mission ended without parking for a reason other than its timeout |
| `mission_timeout` | The mission reached its own `mission_timeout_s` |
| `wall_timeout` | The batch's `--timeout` ran out first; the mission still writes an `interrupted` result while it shuts down |
| `launch_error` | The launcher exited without a `result.json` |
| `interrupted` | The batch received SIGINT, SIGTERM or SIGHUP; the reason names the signal |
| `error` | The runner could not start or watch the launch |

## Scoring

The expected outcome comes from each case's `expected` label in `config/parking_scenarios.json`:
`ACCEPT` and `WAIT_WHILE_BLOCKED` mean the car must park in that case's bay, `REJECT` means it must not.
Exploration (`overview`) must park in any reference bay.

After each run the WP4 evaluator places the final footprint against simulator ground truth, the same
way as `python3 scripts/evaluate_run.py <run> --scenario <case>`.
The car parked in its bay when the footprint lies inside the case's target zone with its heading within
10°. Parking in another bay, or not parking at all, is a correct rejection for a `REJECT` case.

| Verdict | When |
| --- | --- |
| `pass` | The mission ended on its own (`parked`, `failed` or `mission_timeout`), the bay outcome matches the expected one, and no chassis contact was recorded |
| `fail` | Any other finished run, or a run cut short by `wall_timeout`, `launch_error` or `error` |
| `unscored` | The batch was interrupted, or the evaluator could not read the recording (see `evaluation.log`) |

The command exits with 0 when every run passes, 1 otherwise, and 130 when the batch was stopped by a
signal.

## Stopping a batch

Ctrl+C, SIGTERM and SIGHUP (closing the terminal) all stop the batch the same way: the current launch is
stopped, its `outcome.json` and the summaries are written, and no further runs start. Further signals
during that cleanup are ignored, so a second Ctrl+C does not leave Gazebo running or lose the record.
