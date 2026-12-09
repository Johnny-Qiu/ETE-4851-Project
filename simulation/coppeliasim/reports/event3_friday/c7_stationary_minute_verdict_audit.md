# C7 stationary-minute verdict audit

The 2 cm truth-pose rule changed **0 of 56 C7 comparison verdicts**. The only difference in 73 examined traces was the known historical MPPI Evader false flag. The old referee ended that run 40 ms after HIDE began. The patched rule produced no verdict at that time, and the trace ends before the match could reach another verdict.

## C7 verdicts

| Cohort | Traces | Recorded verdicts | Patched differences | Largest displacement across checked pose joins |
|---|---:|---|---:|---:|
| Hunter MPPI, 6 m | 12 | 5 Hunter hits, 7 Evader extractions | 0 | 0 mm |
| Hunter simple, 6 m | 12 | 12 Hunter hits | 0 | 0 mm |
| Evader MPPI/typical, 12 m | 8 | 7 Hunter hits, 1 Evader extraction | 0 | 0.088 mm |
| Evader simple/default, 12 m | 12 | 7 Hunter hits, 5 Evader extractions | 0 | 0.019 mm |
| Evader simple/typical, 6 m | 12 | 7 Hunter hits, 5 Evader extractions | 0 | 0.037 mm |
| **C7 comparison total** | **56** | **38 Hunter hits, 18 Evader extractions** | **0** | **0.088 mm** |

Checks also covered the four interrupted 6 m C7 MPPI Evader traces and the 12 earlier `evgap_1208` traces. None of their recorded verdicts changed. The interrupted batch remains outside the C7 comparison because seed 02/30 cm lost pose updates under host load.

## Only observed verdict difference

| Run | Arrival | Old verdict | Patched verdict at the old stop |
|---|---:|---|---|
| `planner_1208/mppi_evader_typical_seed01_opp30` | 24.720 s | `hunter_wins_rule_evader_moved_in_stationary_minute` at 24.760 s | No terminal verdict |

A logged odometry sample reached 0.05078 m/s near the flag while its centre position was 0.55 mm from the logged HIDE transition pose. That is below the 20 mm displacement threshold. Using all checked candidate pose joins consistent with the recorded opponent timestamp, the largest displacement at the old stop was 7.94 mm. The old verdict is removed on the recorded prefix. The original stop interrupted the match, so its eventual result is unknown.

Evidence is in `/opt/agv-lyrical/runs/event3_friday_planner_1208/mppi_evader_typical_seed01_opp30/{trace.json,result.json,failure.gif}`.

## Scope and verification

- The before verdicts came from each run's recorded referee output. All 73 result files recorded the baseline referee source hash. The audit evaluated the actual patched stationary-minute branch on preterminal referee reports, preserving the recorded arrival time, discovery status, opponent freshness and higher-priority verdicts. This covered 72,527 eligible reports in the C7 comparison.
- For the scripted Evader, used the opponent pose in each referee report. For our Evader, joined the recorded truth-localized `/odometry/filtered` poses to referee reports by simulation time. Old traces record the pose stream and referee reports separately. Their schema omits the precise per-tick own pose consumed by the referee, so the check also tested recorded pose samples from 0.32 s before through 0.08 s after each report. When an opponent sample was present, a candidate own-pose timestamp had to satisfy the referee's 0.16 s opponent freshness gate. The resulting bounds describe recorded samples.
- Core evidence directories under `/opt/agv-lyrical/runs/` were `event3_friday_codex_1208e_hunter_mppi_typical`, `event3_friday_codex_1208e_evader_mppi_typical_s3`, `event3_friday_codex_1208e_evader_simple_default`, `event3_friday_planner_1208c` and `event3_friday_planner_1208d`. The supplemental directories were `event3_friday_codex_1208e_evader_mppi_typical`, `event3_friday_evgap_1208` and the one historical fixture above.
- Baseline checkout `6c4a36e69f1d29a7cce6a0398f08ae437028e7d0`. The baseline referee SHA-256 was `3a019f5ea23e362577b13e0c01d953bec1b4cd90b23dfdbf60e58f718907170d`. The patched referee SHA-256 with LF line endings was `c82d517086910cda0ef127e0dfb8bb6fc4baa14ca329e93927a1584463150cd0`.
- The offline pose check ran via the Windows light lane. `simq wait 1208-225837-codex-c7_referee_pose_join` returned exit code 0.

