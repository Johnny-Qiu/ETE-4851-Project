# Resume prompts after /clear (until Friday 2026-12-11)

Every session writes its state into git before Johnny clears it (docs/OVERNIGHT.md Log, docs/TASKS.md rows,
SHARED_NOTES checkpoint lines), so a cleared session needs only one line to pick up. Paste the line for that terminal.

| Terminal | When to clear | Paste after /clear |
|---|---|---|
| Desktop master planner (ete-4851-project-7c) | After its Log entry says "checkpoint" | `Resume as master planner: follow johnny/overnight/resume_desktop.md.` |
| Desktop worker (ete-4851-project-55) | Idle, after a "ready to clear" message | Nothing. Leave it idle and empty; the planner sends it a self-contained task when needed. |
| Desktop worker (ete-4851-project-93) | Idle (standby) | Nothing (same as 55). |
| Laptop (Remote Control) | After its "Claude (laptop) checkpoint" line in SHARED_NOTES | `Resume laptop work: git pull johnny/dev, read docs/OVERNIGHT.md (Master planner + last Log entries), your "Claude (laptop)" rows in docs/TASKS.md and your newest "Claude (laptop) checkpoint" in docs/SHARED_NOTES.md, then continue the first unfinished row.` |
| Laptop terminal 2 (no Remote Control) | Any time; it shares the Claude 5-hour limit with every other session | `Resume laptop T2: git pull johnny/dev, read docs/OVERNIGHT.md (Master planner + last Log entries) and your "Claude (laptop T2)" row in docs/TASKS.md, then do that row. Laptop T1 owns Event 4: do not touch trader files. Checkpoint = a "Claude (laptop T2) checkpoint" line in SHARED_NOTES + push.` |
| Codex | Start a NEW Codex chat per shift (a long old thread re-reads its whole history) | The current prompt file: `C:\Users\johnn\Projects\_scratch\overnight\codex_prompt_<HHMM>.txt` (newest). |

Overnight the watchdog starts a fresh headless planner run whenever the desktop heartbeat is older than 30 min.
Each run starts with an empty context, so the cleared interactive planner costs nothing while Johnny sleeps.
