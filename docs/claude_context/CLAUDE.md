# Project: Autonomous Ground Vehicle
## What this is
(one or two sentences)
## Hardware / stack
(boards, sensors, languages, libraries)
## How to build and run
(commands)
## Rules
- At session start: `git pull` in ETE-4851-Project/ and read the newest sections of `docs/SHARED_NOTES.md`
  (Codex's sim/Nav2 updates). Codex works on branch `sim/dev`; write `sim/dev` in any prompt drafted for Codex.
- `docs/TASKS.md` is the shared task board: claim a task (move to In progress, push) before working, edit only Claude
  rows, add requests for Codex as Open rows, move finished tasks to Done with the commit hash.
- Ask before deleting files.
- Keep notes of decisions in NOTES.md.

## Where files go (both laptop and desktop)
- Anything the other machine or teammates need goes INSIDE `ETE-4851-Project/` and gets committed + pushed.
  Only private/machine-local things live outside it (this CLAUDE.md, NOTES.md, sync_notes.sh, and big raw data in `data/YYYY-MM-DD_<name>/`).
- Inside the repo, Claude's real-car code goes in `johnny/<area>/` (cameras, config, diagnostics, drive_dashboard,
  race, tug_of_war, ...). Add a new subfolder there before adding a new top-level folder; ask before any new top-level folder.
- Test data: `johnny/test_logs/YYYY-MM-DD_<short-name>/`; Event 4 (Trader) test data in `johnny/event4/test_logs/` (index `johnny/event4/README.md`). Sim code/results: `simulation/<sim>/`. Shared docs: `docs/`.
  CAD/FEA: `hardware/mechanical/`.
- `Updated Files/` and `autonomous_testing/` are frozen snapshots: don't add to them unless asked.
- Throwaway experiments: `~\Projects\_scratch\` (never the Projects root, home folder or Desktop).
- Before ending a session: no stray new files at the repo root or in `autonomous-ground-vehicle/`; say where you put anything new.
