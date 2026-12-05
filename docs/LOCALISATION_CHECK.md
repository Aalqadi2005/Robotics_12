# Localisation check

This checks the localisation chain in the integrated system: the Markov grid search finds the start pose, seeds the particle filter, and the car then navigates on the particle-filter pose. Each run deliberately starts with a wrong pose estimate, and the error is measured against Gazebo ground truth after the run.

## Tool

`parking_lot_sim/scripts/localisation_report.py` reads finished run folders and reports, per run:

| Measure | Meaning |
| --- | --- |
| Seed offset | The deliberate start error (`localization_offset_*`), in metres and degrees |
| Markov to PF | Time from the start of the Markov grid search to seeding the particle filter |
| Markov estimate error | Error of the grid search's last estimate before it first seeds the filter |
| Filter error at handover / at end | Error of the particle filter's own estimate, from the poses logged in `particle_tracking` events |
| Relocalisations | How often the filter lost confidence and went back to the grid search |
| Navigation pose RMSE | Error of the pose the car actually navigates on. This is the SLAM pose with a particle-filter correction of at most 0.12 m (`bounded_particle_alignment`), so it stays close to SLAM even when the filter is wrong |
| Odometry error at end | Raw odometry error over the same run, for comparison |

The filter's own estimate and the navigation pose are reported separately because they can differ by metres: when the filter relocalises onto the wrong row of cars, the bounded navigation pose still follows SLAM.

The map frame is tied to the world by the first SLAM pose, as in `evaluate_run.py`, so the particle-filter error also includes any SLAM map distortion after start-up. Ground truth is read from `run.csv`, or from `ground_truth.csv` written by the separate recorder.

```bash
cd parking_lot_sim
python3 scripts/localisation_report.py results/<run 1> results/<run 2> ... --plot localisation.png --json localisation.json
```

It prints a Markdown table and, with `--plot`, draws particle-filter error and odometry error over time for every run.

## Test protocol

The grid search covers ±3.2 m and ±30° around the expected start (`MarkovGrid` in `parking_localization.py`), so the offsets step up to its edge and one goes beyond it.

Six runs from the default entrance, headless, each stopped after 4 minutes of wall time. That is enough for the grid search, the handover and a long stretch of tracking. The car does not need to park for this check.

| Run | Arguments | Purpose |
| --- | --- | --- |
| L0 | (none) | Baseline, correct start estimate |
| L1 | `localization_offset_x:=0.5` | Small position error |
| L2 | `localization_offset_x:=1.0 localization_offset_y:=0.5 localization_offset_yaw:=0.1` | Medium error |
| L3 | `localization_offset_x:=-1.5 localization_offset_y:=1.0 localization_offset_yaw:=-0.2` | Large error, other direction |
| L4 | `localization_offset_x:=2.5 localization_offset_yaw:=0.35` | Near the edge of the grid search |
| L5 | `localization_offset_x:=4.0` | Outside the grid search, expected to fail |

```bash
cd parking_lot_sim
timeout 240 bash run_autonomous.sh gui:=false rviz:=false <arguments>
```

The launcher prints each run folder. After the six runs:

```bash
python3 scripts/localisation_report.py results/<L0> results/<L1> results/<L2> results/<L3> results/<L4> results/<L5> \
  --plot ../docs/images/localisation_check.png --json ../docs/localisation_check.json
```

## Results

To be filled in from the runs above: paste the printed table here, add `images/localisation_check.png`, and state in two or three sentences up to which start error the filter recovered, how quickly, and what happened beyond it.
