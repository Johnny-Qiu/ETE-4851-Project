# FRIDAY_CARD.md headless launch check (2026-12-10, Claude Code desktop)

Every `ros2 launch` line of `docs/FRIDAY_CARD.md` (johnny/dev df6da15, 12 lines, the env-prefixed Trader lines included).
Each was launched alone in WSL AGV-Lyrical, with no car and no simulator, for 14 s with HOME pointing at a folder holding `~/ETE-4851-Project`.
It was then stopped with SIGINT on its process group. simq 1210-090452-claude-card_launch6. Script: `card_launch.sh`.

**Result: every line parses and starts; no unknown argument, no launch exception, no parameter error.**
The nodes that died did so for one of three expected reasons:
- `base_node` (car.launch, race_car): no STM32 serial port. That is the hardware.
- `beeper_node` (game_car): `gpioset not found`. That is the Pi's GPIO.
- `tracker_node`, `game_adapter`, `lane_node` exit 1 and `planner_server` -6: all at the end-of-test SIGINT
  (ExternalShutdownException / Nav2 preshutdown "transition 13"), not at start-up.

Nodes up per line: `nodes_by_line.txt`. Errors per line: `errors_by_line.txt`.
Earlier runs (card_launch .. card_launch5) had harness faults: CRLF in the card copy gave `evader_profile:=typical\r`, and the env-prefixed lines were skipped. They are superseded.
