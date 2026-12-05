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

Six runs on `main`, each stopped after 4 minutes of wall time (about 100 s of simulation).

| Run | Seed offset | Markov to PF (s) | Markov estimate error (m) | Filter error at handover (m) | Filter error at end (m) | Relocalisations | Navigation pose RMSE (m) | Odometry error at end (m) |
|---|---|---|---|---|---|---|---|---|
| L0 | none | 0.9 | 0.46 | 0.54 | 4.79 | 2 | 0.08 | 0.08 |
| L1 | 0.50 m | 0.8 | 0.46 | 0.43 | 2.69 | 1 | 0.10 | 0.25 |
| L2 | 1.12 m, 5.7° | 0.9 | 0.32 | 0.25 | 0.07 | 0 | 0.06 | 0.06 |
| L3 | 1.80 m, 11.5° | 0.7 | 0.50 | 0.29 | 0.09 | 0 | 0.04 | 0.20 |
| L4 | 2.50 m, 20.1° | 0.7 | 0.46 | 0.39 | 2.77 | 1 | 0.09 | 0.13 |
| L5 | 4.00 m | 1.2 | 0.87 | 0.78 | 1.55 | 0 | 0.08 | 0.35 |

![Localisation check](images/localisation_check.png)

### What this shows

The Markov grid search found the start pose and handed over to the particle filter in under 1.2 s in every run, including a start estimate that was 2.5 m and 20° off. At handover the filter was 0.25–0.78 m from the true position. The worst was L5, whose true position was outside the ±3.2 m search window.

After handover the runs split in two. In L2 and L3 the filter never relocalised and settled within 0.1 m. In L0, L1 and L4 it lost confidence, searched again and locked onto the wrong place further along the aisle, ending 2.7–4.8 m off. This happened even in L0, which started with no offset, so the cause is the repeated rows of identical parked cars rather than the start error. In L5 the filter never fully recovered from starting outside the search window and ended 1.5 m off.

The car itself stayed within 0.04–0.10 m of the true position in all six runs. It does not drive on the filter's estimate directly. It drives on the SLAM pose with at most 0.12 m of correction from the filter (`bounded_particle_alignment`), so a wrong filter estimate cannot pull it far. The localisation the car relies on is therefore SLAM with a small filter correction, and the "PF RMSE" from `evaluate_run.py` measures that combined pose, not the particle filter on its own.

These runs are short (about 100 s of simulation), so odometry drift is small here (at most 0.35 m) and they say little about long-term drift.

### Next steps

- Keep more than one hypothesis when relocalising, or reject a new pose that jumps far from the SLAM pose, so the filter cannot lock onto a neighbouring row.
- Widen the initial search, or grow it when the scan match stays poor, so starts outside ±3.2 m can recover.