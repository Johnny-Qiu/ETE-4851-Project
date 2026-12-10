# Trader prestage-A simulation acceptance

Prestage-A passed one of two cases from seed 20261201. Case 1 cut post_2 → post_4 route reverse from 1.605 m to 0.001 m. Case 2 traveled 0.002 m in route reverse and exceeded the staging-zone limit by 0.686 m. Both runs credited four trades and exited with zero contacts and zero docking restarts.

Candidate commit `58b01a3`. Baseline [Dubins staging acceptance](trader_dubins_staging_acceptance_20261203.json). Start scenarios, scene hash, and tuning parameters match across both benchmark runs. Grass, oracle tags, and truth localization. Native Windows CoppeliaSim on Ryzen 5 1600 with 15.9 GiB RAM, plus ROS 2 Lyrical in WSL2.

The candidate enables prestaging by default. The benchmark wrapper selects `mppi_tuned.json`.

Raw [benchmark result](trader_prestage_a_acceptance_20261204.json). Run directory `/opt/agv-lyrical/runs/trader_prestage_a.4HTYZH`.

| Case | Version | Acceptance | Timing | Delivery | Real-time factor | Trades | Time (s) | Restarts | Contact steps | Premature exit | Post 4 route to capture (s) | Post 4 reverse command runs |
|---|---|---|---|---|---:|---:|---:|---:|---:|---|---:|---:|
| 1 | Baseline | FAIL | PASS | PASS | 0.980 | 4 | 308.14 | 0 | 0 | No | 57.20 | 18 |
| 1 | Prestage-A | PASS | PASS | PASS | 0.974 | 4 | 290.40 | 0 | 0 | No | 23.70 | 0 |
| 2 | Baseline | PASS | PASS | PASS | 0.997 | 4 | 271.16 | 0 | 0 | No | 22.58 | 2 |
| 2 | Prestage-A | FAIL | PASS | PASS | 0.987 | 4 | 290.44 | 0 | 0 | No | 24.54 | 1 |

The departure limit is 0.85 m. Each audited route allows 1.60 m of additional reversing, with measured reverse speed above 0.03 m/s allowed only within 1.10 m of staging. Route distances begin after the previous trade's departure check. The full-match audit starts at the first credited trade. Start legs use the same truth-pose reverse measurement for reference and carry no departure or route gate.

| Case | Version | Leg | Departure reverse (m) | Route reverse (m) | Farthest reverse from staging (m) | Restarts on arrival | Departure / route distance / staging zone |
|---|---|---|---:|---:|---:|---:|---|
| 1 | Baseline | start → post_3 | — | 1.987 | 11.833 | 0 | — |
| 1 | Baseline | post_3 → post_1 | 0.797 | 0.241 | 0.062 | 0 | PASS / PASS / PASS |
| 1 | Baseline | post_1 → post_2 | 0.797 | 0.150 | 0.164 | 0 | PASS / PASS / PASS |
| 1 | Baseline | post_2 → post_4 | 0.796 | 1.605 | 0.421 | 0 | PASS / FAIL / PASS |
| 1 | Baseline | post_4 → exit | 0.797 | 0.000 | — | 0 | PASS / PASS / PASS |
| 1 | Prestage-A | start → post_3 | — | 1.788 | 11.833 | 0 | — |
| 1 | Prestage-A | post_3 → post_1 | 0.795 | 0.000 | — | 0 | PASS / PASS / PASS |
| 1 | Prestage-A | post_1 → post_2 | 0.801 | 0.001 | — | 0 | PASS / PASS / PASS |
| 1 | Prestage-A | post_2 → post_4 | 0.794 | 0.001 | — | 0 | PASS / PASS / PASS |
| 1 | Prestage-A | post_4 → exit | 0.798 | 0.000 | — | 0 | PASS / PASS / PASS |
| 2 | Baseline | start → post_3 | — | 0.576 | 11.713 | 0 | — |
| 2 | Baseline | post_3 → post_1 | 0.795 | 0.193 | 0.124 | 0 | PASS / PASS / PASS |
| 2 | Baseline | post_1 → post_2 | 0.799 | 0.262 | 0.183 | 0 | PASS / PASS / PASS |
| 2 | Baseline | post_2 → post_4 | 0.798 | 0.196 | 0.186 | 0 | PASS / PASS / PASS |
| 2 | Baseline | post_4 → exit | 0.794 | 0.000 | — | 0 | PASS / PASS / PASS |
| 2 | Prestage-A | start → post_3 | — | 0.514 | 11.719 | 0 | — |
| 2 | Prestage-A | post_3 → post_1 | 0.798 | 0.001 | — | 0 | PASS / PASS / PASS |
| 2 | Prestage-A | post_1 → post_2 | 0.797 | 0.001 | — | 0 | PASS / PASS / PASS |
| 2 | Prestage-A | post_2 → post_4 | 0.798 | 0.002 | 1.785 | 0 | PASS / PASS / FAIL |
| 2 | Prestage-A | post_4 → exit | 0.797 | 0.000 | — | 0 | PASS / PASS / PASS |

The following cropped bundles replayed identically to the full traces.

- [prestage_a_20261204_seed01_post_4](trader_legs/prestage_a_20261204_seed01_post_4/)
- [prestage_a_20261204_seed02_post_4](trader_legs/prestage_a_20261204_seed02_post_4/)
