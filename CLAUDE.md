# Claude Code: project rules (this repo, laptop and desktop)

Codex follows `AGENTS.md`; the same ownership rules apply to Claude Code. Johnny's private, machine-local notes
stay outside the repo; redacted copies are in `docs/claude_context/`.

## Where files go (both laptop and desktop)
- Anything the other machine or teammates need goes INSIDE ETE-4851-Project/ and gets committed + pushed.
  Only private/machine-local things live outside it (CLAUDE.md, NOTES.md, sync_notes.sh, raw data dumps).
- Claude's real-car code: johnny/<area>/. Add a subfolder there before a new top-level folder; ask before
  any new top-level folder.
- Test data: johnny/test_logs/YYYY-MM-DD_<short-name>/; Event 4 (Trader) test data in johnny/event4/test_logs/ (index johnny/event4/README.md). Sim code/results: simulation/<sim>/.
  Shared docs: docs/. CAD/FEA: hardware/mechanical/.
- Updated Files/ and autonomous_testing/ are frozen snapshots: don't add to them unless asked.
- Throwaway experiments: C:\Users\johnn\Projects\_scratch\ (never Projects root, home or Desktop).
- Before ending a session: no stray new files at the repo root or project folder; say where you put anything new.
- One project folder per machine: ETE-4851-Project. Switch branches in it; no extra worktrees or copies in Projects.
  Event 3 videos: simulation/match2d/videos/.