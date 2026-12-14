# Competition archive: last step paused until the new USB stick arrives

Status 2026-12-13 16:30: **paused**. Waiting for a SanDisk USB stick, ordered 12-13 and due in 1-2 days.
Everything else is done. See docs/COMPETITION_2026-12-11.md (section 9 covers the bags).

## Where everything is now

| What | Where | Status |
|---|---|---|
| All 45 bags, zstd-compressed (975 MB) + `SHA256SUMS` | laptop `data/2026-12-11_competition_archive/bags_zst/` (verified) | copy 1 |
| Same bags | Pi SD card `~/test_logs_zst/` (teammate's SD image) | copy 2: don't wipe the card until the stick copy is verified |
| Run logs, heat index, timelines, figures | repo `johnny/test_logs/2026-12-11_competition_day/` | done, in git |
| Claude Code transcripts 12-10..12-13 (6 files, 43 MB) | laptop `data/2026-12-11_competition_archive/transcripts/` | done (laptop, 12-13); private, never commit |
| Pi system snapshot + all non-bag Pi logs (`pi_other_logs.tar.zst`, checksum-verified) | laptop `data/2026-12-11_competition_archive/` | done (laptop, 12-13) |

The first stick (generic "General UDisk", 14.6 GB) **failed** the desktop test on 12-13. Its capacity is fake: writes past ~0.4 GB wrap onto the file table. Don't use it.
The desktop watchdog and the simq queue were removed 12-12. Laptop checked 12-13: no `ETE4851 Claude watchdog laptop` task exists (209 tasks searched) and no simq/WSL process runs: nothing to remove.

## When the stick arrives (~45 min, mostly waiting)

1. **Test it on the desktop:** `powershell -ExecutionPolicy Bypass -File johnny\diagnostics\usb_capacity_test.ps1 -Mode write`.
   Eject, unplug and replug, then run `-Mode verify` (must print PASS), then `-Mode clean`. Pass `-Drive E` if it isn't D:.
2. **Laptop:** copy `data/2026-12-11_competition_archive/` to the stick: bags_zst (975 MB) + transcripts + pi_system + pi_other_logs, about 1.1 GB in all
   (any genuine stick of 4 GB or more is enough). Do not copy the uncompressed `bags/` folder: it is redundant.
   In the stick's bags_zst folder, run `sha256sum -c SHA256SUMS`: every line must say OK.
3. Update docs/COMPETITION_2026-12-11.md section 9 with "USB stick: verified <date>". Only then can the teammate wipe the Pi card,
   and only then delete laptop copies, if space is needed. Ideally keep the laptop copy as a second copy.
4. **Last step: pull request `johnny/dev` -> `main`** (Johnny reviews and merges), so the repo front page shows the final
   competition version. Leave the experiment branches unmerged. Desktop-only scratch work (unpushed Trader MPPI/traffic
   commits, opponent-camera experiment, e4n scratch) was folded into johnny/dev 12-14 (opponent-camera experiment in simulation/coppeliasim, the one unlanded Trader idea in simulation/trader2d/unlanded/); scratch copies pruned.
   Agreed with Johnny 12-13: after the stick verifies, delete only the laptop's UNCOMPRESSED `data/2026-12-11_competition_archive/bags/`
   (1.1 GB, partial) and `data/2026-12-11_grass_bags/` (127 MB); keep `bags_zst/`.

To resume, tell Claude on either machine: "continue the competition archive, see docs/COMPETITION_ARCHIVE_TODO.md".
