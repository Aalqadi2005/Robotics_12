# Run replay

`parking_lot_sim/scripts/run_replay.py` replays a finished run offline from the files every run already writes: `run.csv`, `decisions.jsonl`, `result.json` and the saved `parking_map.pgm`/`.yaml`. It needs no ROS or Gazebo, only Python 3 with NumPy and Matplotlib (`sudo apt install python3-matplotlib`).

```bash
cd parking_lot_sim
python3 scripts/run_replay.py results/<run folder>                     # replay.png in the run folder
python3 scripts/run_replay.py results/<run folder> --at 115 --at 168   # plus close-up snapshots at those times
python3 scripts/run_replay.py results/<run folder> --gif replay.gif    # plus an animation (--step seconds per frame)
python3 scripts/run_replay.py results/<run folder> --json              # key moments as JSON
```

## What it shows

| Part | Content |
| --- | --- |
| Map panel | The robot's own saved map in the odometry frame. The path is coloured forward, reverse or stopped. The final footprint is green if the car parked, red otherwise. |
| Key moments | Numbered markers for reversing stretches, stops of 2 s or more (with the guard state that held the car), recoveries (forward or reverse), interruptions and their reason, rejected bays, inspections, the parking manoeuvre and the outcome. Moments in the same place share one label. |
| Moment list | The same numbers with time and detail, plus a count of rejected survey goals by reason. |
| Timeline | Odometry speed against simulation time, with a line at every key moment. |
| Ground truth | When the run recorded it (in `run.csv`, or in `ground_truth.csv` from the separate recorder), the true path is drawn dashed, aligned at the start. The gap between the two lines is the odometry drift. It is only drawn, never used. |

`--at T` draws a close-up around the car at time `T` with its footprint and the decisions logged within 3 s.

## Examples (v0.7.4 on `main`, headless on a 2-core machine)

An exploring run that gave up with `no_new_reachable_observation_or_verified_bay`. The moments show repeated `commanded_stop` holds, interruptions and short reversing recoveries at the east end of the south aisle before the failure; 11 survey goals were rejected for an occupied sweep and 6 for a moving obstacle.

![Exploring run that stalled](images/run_replay/explore_stall.png)

A single-pass run that inspected the five stations and parked in station 5.

![Single-pass run that parked](images/run_replay/single_pass_parked.png)

## Tests

`parking_lot_sim/tests/test_run_replay.py` builds a synthetic run folder and checks loading (including runs with no map or no ground truth, and ground truth from the separate recorder file), the forward/stop/reverse split, the key moments, label merging, the footprint outline and image export.
