# system_tests

End-to-end integration test nodes verifying multi-node interactions across V1–V5.

## Scenarios

| Executable | Scenario | What It Verifies |
| :--- | :--- | :--- |
| `mission_test` | Nominal mission (`100%` battery) | Takeoff & waypoint flight commands on `/cmd_vel` |
| `obstacle_test` | Synthetic `person` on `/detections` | `/obstacle_detected` toggle & `BehaviorManager` avoidance |
| `battery_test` | Battery drops `80% -> 25% -> 10%` | RTL (`< 30%`) and immediate `LAND` (`< 15%`) |
| `failsafe_test` | `/odom` published for 2s then dropped | Watchdog `FREEZE` → `HOVER` → `EMERGENCY_LAND` |

## Build & Run

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select system_tests
source install/setup.bash

# Terminal 1 (launch full simulation stack)
ros2 launch launch_pkg simulation.launch.py

# Terminal 2 (run a test scenario)
ros2 run system_tests obstacle_test

# Or run the full 26-check workspace verification suite (`Tests 1a–11d`):
python3 ~/autonomous_drone_ws/run_full_sim_test.py
```
