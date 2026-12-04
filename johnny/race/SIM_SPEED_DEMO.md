# Event 2 full-speed CoppeliaSim demo

This is the simulation shown in the chat: drive uphill at 100% requested speed,
cross the top tape target, immediately request reverse, then return downhill.
It has no programmed stationary turnaround wait. Actual simulated velocity
decelerates through zero before becoming negative.

![Full-speed CoppeliaSim replay](event2_full_speed.gif)

All demo files are directly in this existing `johnny/race` folder.

| File | Purpose |
|---|---|
| `Event2_Speed_Demo.ttt` | Portable 6 m, 5 degree QA scene, including tracking replay camera |
| `sim_speed_demo.py` | Runs the simulation, displays the tracking view and records the GIF/result |
| `sim_continuous_reverse.py` | Simulation controller variant without the baseline stopped-turnaround sequence |
| `test_sim_continuous_reverse.py` | Four offline policy checks |
| `event2_full_speed.gif` | Replay rendered inside CoppeliaSim, 10 frames per simulated second |
| `event2_full_speed_result.json` | Measured results, command/motion samples, source fingerprints and original baseline checks |

## Run from the repository root

Use a separate CoppeliaSim instance so loading the demo does not replace another
open scene. For a standard Windows installation, start it with:

```powershell
& "C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\coppeliaSim.exe" -GzmqRemoteApi.rpcPort=23010 -GwsRemoteApi.port=23060
```

Leave that instance stopped. In another terminal, from the repository root:

```powershell
python -m pip install -r simulation/coppeliasim/requirements.txt
python -B johnny/race/test_sim_continuous_reverse.py
python -B johnny/race/sim_speed_demo.py --port 23010
```

The default speed fraction is `1.0`. The runner loads the supplied scene and
writes the replay and result directly beside the script. It creates no folders.
To select a lower speed, add `--speed-fraction 0.5`. The scene by itself contains
the robot and course; the Python runner supplies the autonomous commands.

## Scope of the result

The example is a **6 m / 5 degree QA course**, not the approximately 28.84 m /
6 degree field estimate in the newest shared notes. The actual car measurements
come from the shared configuration; native wheel/IMU, scan and image schedules
remain 25/25, 10 and approximately 30 Hz. Native camera/lane ground truth supplies
the controller observations. This does not test the real image detector or ROS
transport. GIF playback follows simulation time; live wall-clock rendering can
be slower than real time.

`sim_continuous_reverse.py` is **simulation only**. It is not selected by the
existing physical-car `race_go.py`, `race_car.launch.py` or production
`robot_navigation.Race`. It requires fresh front/rear lane and wheel input for
the immediate reversal and inherits the normal missing-input and final-stop
behavior. Single-axle front steering is used uphill and rear steering in reverse;
this demo does not use Nav2/MPPI or crab steering.

The result preserves `baseline_acceptance` even though the demo deliberately
fails its `stopped_before_reverse` requirement. Its old `turnaround_target`
check also measures the RETURN handoff as a resting endpoint, which does not
apply to this moving handoff. The demo's separate checks retain lane containment,
independent far-edge crossings, zero contacts, source rates and steering modes,
and require a negative command while measured speed is still positive.

The signed reversal uses the simulator's existing empirical response. That
reversal transient has not been measured on the physical drivetrain. No Pi,
actuator or firmware action is performed by this demo.
