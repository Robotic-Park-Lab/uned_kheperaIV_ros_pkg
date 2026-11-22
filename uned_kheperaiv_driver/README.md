# uned_kheperaiv_driver

`ament_python` package with the **two** Khepera IV drivers — the physical one and the Webots one — plus the modules shared by them, with the same layout as `uned_crazyflie_driver`.

## Structure

- **`kheperaIV_client_driver.py`** (entry point `kheperaIV_client_driver`): `KheperaIVDriver`, a TCP client that talks to the C program running on the robot's own onboard embedded Linux (`scripts/server.c` at the repo root, built against `libkhepera` — see the root README and `scripts/Makefile`). One node per physical robot, launched with `namespace=<robot_id>`. Not changed by the 2026-11-22 migration (only whitespace lint), because it can't be verified without a real robot.
- **`webots_driver.py`**: `KheperaWebotsDriver`, the **virtual** Khepera IV in Webots. Not a `ros2 run` node: `webots_ros2_driver` loads it from the robot's URDF, `<plugin type="uned_kheperaiv_driver.webots_driver.KheperaWebotsDriver">`. It moved here from `uned_kheperaiv_webots/khepera_driver.py` on 2026-11-22; the old class path still works through an alias in that package.
- **`driver_config.py`**: `resolve_driver_config()` (read-only per-robot configuration, every key present with defaults) and `resolve_variable_config()` (initial run-time state).
- **`multi_agent_config.py`**: `parse_relationship()` and `load_formation_params()` — formation task set-up (relationships, law, event thresholds, publishers, timer).
- **`pid_controller.py`**: `PIDController`, shared by both drivers.
- **`agent.py`**: `Agent`, neighbour tracking for the Webots driver (distance/point/geometry targets, RViz markers). From its parent it only uses `driver_cfg`, `id`, `agent_list` and `current_pose()`.

### Two `Agent` classes, on purpose

`kheperaIV_client_driver.py` has its **own**, separate `Agent` class (not this module's), which talks to the physical robot over the real TCP socket protocol (`self.sock.sendall(...)`, `"n <id> <d> <k>"`/`"m <id> <x> <y> <z>"` commands understood by `scripts/server.c`). It is **not** unified with `agent.py`'s `Agent`: the two solve different problems (real socket protocol vs. ROS-only simulated tracking), and merging them would change real hardware-facing behaviour that can't be verified without a physical robot.

## Webots driver (2026-11-22 migration)

Same state model as `CrazyflieWebotsDriver`:

| Container | Contents |
|---|---|
| `self.driver_cfg` | Read-only configuration: `physical`/`digital_twin`, `communication`, `local_pose`/`path`/`local_twist`/`mars_data`, low-level controller (`controller_enable`, `controller_ipc`) and the formation task (`task_type`, `task_role`, `task_enable`, `task_contr_*`). |
| `self.variables` | Run-time state: `pose`, `target_pose`, `target_twist`, `formation`, `controller_type` (**the formation law**), `N`, event-trigger state, `position_control`/`velocity_control`, `formation_velocity`, IPC integral `eomas`. |
| `self.publisher` / `self.subscriber` | ROS interfaces; `goal_pose`, `global_error` and `event_fx/fy/fz` are added by `load_formation_params()`. |

**Formation laws.** Each task/law pair now has its timer:

| `task.type` | `task.controller.type` | Method |
|---|---|---|
| `distance` | `gradient`, `ML1`, `ML2`, `ML3` (+ `_p`/`_v`) | `distance_gradient_controller()` |
| `distance` | `pid` | `distance_pid_controller()` |
| `pose` | `gradient` | `pose_gradient_controller()` |
| `pose` | `pid` | `pose_pid_controller()` |
| `reactive` | any | `reactive_controller()` (the herding "sheep") |

Before the migration only the gradient/ML laws and the reactive one had a timer, and `pose` relationships were not even parsed, so `pid` and `pose` formations did nothing in Webots. `ML1`/`ML2`/`ML3` without a compatible surface are rejected at start-up (`ML2` and `ML3` only with a sphere).

**How the action reaches the wheels.** The Khepera IV is a differential robot:

- `_v` laws: the law output (dx, dy) is the desired planar velocity, applied in `step()` by feedback linearization of a point `FL_OFFSET` = 5 cm ahead of the axle: `v = vx·cosθ + vy·sinθ`, `ω = (−vx·sinθ + vy·cosθ)/FL_OFFSET`, then wheel speeds in SI units (`drive_si()`, radius 0.021 m, axle 0.1054 m, saturating v and ω together). Before, `_v` sent `2·dx` as forward body speed through the open-loop mixer, ignoring `dy` and the world frame, so the robot barely moved.
- `_p`, no suffix, `pid`, `pose` and `reactive` laws: a position step `target_pose = pose + (dx, dy)` followed by the position controller (IPC or force field), as before.

**Other fixes.** The driver now also subscribes to `<id>/target_pose` (the supervisor's topic, as in the Crazyflie driver; `goal_pose` is dropped when the formation task starts, so Khepera robots never received their pre-formation goals). The force-field controller computed a twist but never commanded the motors. `take_off`/`land`/`end`/`led-*` orders are ignored instead of being logged as errors. Publishers that are disabled in the YAML (`local_pose`, `mars_data`, …) are no longer used unconditionally. The initial target no longer overwrites `x` twice.

**Validated in Webots** (`basicTimeStep 20`): web-builder hybrid fleet (4 Crazyflie + 3 Khepera IV, `gradient_v`): Khepera `global_error` from 4.5–7 to ≤ 0.11 (it stayed at 1.28 before), drones ≤ 0.02; three Kheperas alone with `gradient_p`, distance `pid`, `pose` gradient and `pose` `pid`: every pair within 2 cm of its desired distance; herding (reactive sheep) unchanged, through the new plugin path.

**Known limit, not changed:** the IPC caps the wheel command at 1 rad/s (≈ 2 cm/s). Short pre-formation phases (the web-builder hybrid template gives 4 s) are not enough for the Kheperas to reach their slots, and the distance law can then settle in a wrong configuration; with 45 s it converges.

**Known limit, not changed:** with position-step laws (`_p` or no suffix), once the step drops below 1 cm the IPC's dead band stops the robot. In `Demo_formation_webots.yaml` (4 Khepera IV, `gradient`) the square forms (Σ error 16 → 0.28) but stays 7–10 % too large. Applying position-step laws through the same feedback linearization as `_v` would remove it, but it changes the dynamics of the existing Webots experiments that use these laws, so it is left for you to decide.

## Tests

- `test_formation_config.py` (2026-11-22): `parse_relationship()` formats; `resolve_driver_config()` defaults; every task/law pair gets its timer; laws without a surface are rejected; `_v` sets the velocity mode and `_p` a position step; flight orders are ignored.
- `test_pid_controller.py`: `PIDController.update()`/`eval_threshold()`.
- `test_agent.py`: `Agent` against a minimal fake node/parent.
- `colcon test`: 24 pass and 1 is skipped, including `flake8`/`pep257`/`copyright`.
- **Not tested**: `KheperaIVDriver` (real TCP socket to hardware) and its own `Agent` class.
