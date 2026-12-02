# Randomized Events 3/4 evaluation — 2026-12-01

**Six complete scenario evaluations, N=2 per role.** Hunter passes2/2, Evader1/2,
Trader0/2 under the strict0.25m whole-departure reverse policy. Both Traders
complete four valid trades plus exit without contacts, but policy failures are
not wins. This small, deliberately bounded QA sample is not a win-rate estimate.

reports/events_randomized.json contains final metrics/full results. Original
events_randomized_v1.json is retained, including one timing-invalid run repeated
alone; event_trader_random_serial.json records that repeat. Profiles/scenario
and actual controller parameter readbacks are identical for the replaced case.

| Role/case | Result | Time used s | Valid achievements | Collision steps | OOB | Largest departure reverse m |
|---|---|---:|---|---:|---|---:|
| Evader1 | FAIL, reverse-cover collision | 5.98 | none | 32 | no | — |
| Evader2 | PASS, extracted | 111.04 | opposite hide-zone signs independently verified | 0 | no | — |
| Hunter1 | PASS, valid hit | 89.26 | 1 confirmed continuous shot | 0 | no | — |
| Hunter2 | PASS, valid hit | 87.80 | 1 confirmed continuous shot | 0 | no | — |
| Trader1 | FAIL, reverse cap | 288.66 | 4 valid trades + exit | 0 | no | 6.7201 |
| Trader2, serial repeat | FAIL, reverse cap | 210.00 | 4 valid trades + exit | 0 | no | 2.6303 |

Time is the first observed DONE transition (or stop-on-contact/timeout time),
not ROS startup. Core decisions can precede the sampled transition by one
feedback period. Organizer point/penalty formula remains unconfirmed, so points
are null; actual valid trades/shots/extraction and strict policy validity are
reported. No arbitrary points or shortened direct-undock proxy are substituted.

## Scenario and execution

Seed20261201 deterministically generates own startx/y in[-0.25,+0.25]m, yaw
in[-pi,+pi], cover/initial opponent positions and move timing from explicitly
bounded ranges. Baseline JSONs remain unchanged. These are QA variations near
the prescribed centre, not a measured distribution or changed competition rule.
Only scenario generation is deterministic; Nav2 sampling and physics can vary.

Native CoppeliaSim,20ms callbacks/5ms Newton, source J6=0.21s, calibrated drift/
launch slip, command/feedback25Hz, LiDAR10Hz, cameras30Hz. Nav2 1.5.2 uses selected
config/mppi_tuned.json (bc6806c,28/28 controller matrix), stock Ackermann with
opposite-phase-equivalentR0.39651m, no crab. Source hashes and actual parameter
readbacks are recorded per run. Truth localization, oracle opponents/tags and
LiDAR-gated tag fixtures isolate strategy; this is not real perception evidence.

All final-selected runs pass stamped sensor rates, delivery and near-real-time
gates. Running a second native renderer concurrently dropped the original
Trader2/candidate RTF below the gate; those failures were retained and the same
Trader2 scenario repeated serially (RTF1.00008, passing delivery/rates). Future
live acceptance must run one simulator at a time. Original simulator preserved;
temporary audit/test instance and its pacer were stopped afterward.

## Findings and follow-up

Evader1 starts facing southwest with cover northeast.100 of101 moving samples
are reverse, up to1.006m/s; cover is behind the front-only LiDAR, so planning
backs into it. event_evader_random_reverse.json preserves the failure. The
centred fixed Evader success did not establish arbitrary-heading safety.

An explicit forward_only candidate sets Smac DUBIN, MPPI vx_min0, removes BackUp
and blocks reverse at final event command authority. It is defaultfalse, forbidden
for Trader, and not selected. Its first test stalled at the backward-facing
start and missed deployment55s; event_evader_forward_only_initial.json retains
that failure. A revised opt-in candidate uses short planner/collision-checked
forward-arc goals with source-derived radius,0.4m/s limit and measured stopped
handoffs before normal deployment; native validation is in progress. It never
bypasses Nav2 with a blind direct steering command.

Trader's direct0.235m cutoff does not constrain subsequent Nav2 reversal. Strict
whole-trace validation includes coast/curves/exit paths. Hard course limit versus
retunable strategy target remains a user clarification; no relaxation is assumed.

Reproduce serially after sourcing AGV-Lyrical/environment and install setup,
with native_pacer.py on23010 idle and the dedicated simulator stopped:

```bash
python3 simulation/coppeliasim/runtime/event_benchmark.py \
  --sim-host 192.168.86.53 --output /opt/agv-lyrical/runs/events_randomized_NEW \
  --n 2 --seed 20261201
```

Each scenario checkpoints result.json, trace.json and process logs; the batch
continues through losses. Use a fresh output after numerical source changes.
All108 navigation unit tests pass; scoring regressions prohibit awarding wins
without referee evidence or treating Trader reverse failure as a valid win.
No Pi/base/hardware commands were issued.
