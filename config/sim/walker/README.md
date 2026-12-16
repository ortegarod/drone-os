# Walking person for Follow tests

A static Gazebo Fuel person model (`Casual female`, spawned as `walker` by [config/sim/scripts/spawn_targets.sh](../scripts/spawn_targets.sh)) is moved along a closed loop near `drone1`'s Home in `baylands` by `walker_mover.py` (systemd user template [config/sim/systemd/droneos-walker@.service](../systemd/droneos-walker@.service), launched via `config/sim/scripts/run.sh walker`): it calls `/world/<world>/set_pose` at ~20 Hz using **sim time** (`/world/<world>/clock`), maintaining `1.2 m/s` in sim time at any real-time factor (RTF). Yaw follows the direction of travel; the static mesh glides without skeletal animation.

- **Default loop** (N/E metres from `drone1` Home, NED): `-12/-18 -> -28/-18 -> -28/-24 -> -12/-24` (44 m perimeter, ~37 s sim time per lap). Centre `N -20 E -21` (~29 m from Home along heading `227`), over open ground (`>= 4 m` from tree islands, `>= 6 m` from the parked SUV and standing people). Gazebo ENU = `(0.98 + E, 0.01 + N)`. World files (`config/sim/worlds/*.env`) set `WALKER_LOOP_NE` and `HOME_GZ_X`/`HOME_GZ_Y`; if a world omits `WALKER_LOOP_NE`, `run.sh walker` exits cleanly.
- **Install & run**: [config/sim/install.sh](../install.sh) installs `droneos-walker@.service`, and [config/sim/scripts/sim_up.sh](../scripts/sim_up.sh) starts `droneos-walker@<sim>.service` alongside `droneos-gz@<sim>.service` and spawns the target models via `config/sim/scripts/spawn_targets.sh`. While the world or `walker` model is absent across restarts, `walker_mover.py` retries every 1 s without failing and resumes automatically once `spawn_targets.sh` places the model.
- **Environment variables**: `WALKER_WORLD` (`baylands`), `WALKER_LOOP_NE` (JSON `[[n,e], ...]`), `WALKER_HOME_GZ` (`"x,y"`), `WALKER_MODEL` (`walker`), `WALKER_SPEED` (`1.2`), `WALKER_HZ` (`20`), `WALKER_YAW_OFFSET` (rad, `0`).
- **Design note**: An earlier Gazebo `<actor>` (`Mingfei/actor` `walk.dae`) was detected in only 20 % of frames from 30 m and could not be removed cleanly via `gz-sim` `/remove`; the `set_pose` Fuel mesh replaced it.

Measured (`drone1` hovering at Home, 32 m, heading 227, Edge TPU SSD MobileNet v2, 22 passes, `1280x960`):
- Walker labelled `person` in **102/195 messages (52 %)**, mean score `0.73` (max `0.93`), hits across the full loop (`N -29..-12, E -24..-17`), `0` false-positive people elsewhere (`<actor>`: `40/197`, 20 %).
- Ground speed: `0.90–1.02 m/s` wall time at RTF ~`0.8` (~`1.2 m/s` sim time).
- Overall RTF `0.795` (120 s on the ground with three HD cameras + three detectors + walker).
