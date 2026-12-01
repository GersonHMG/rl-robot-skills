# small_engine

A minimal version of the Sysmic engine for working with **one real robot**:
it receives SSL-Vision, drives the robot through the radio, and records
everything to CSV. No AI. About 1000 lines of Rust.

```
SSL-Vision (multicast UDP) ──> vision.rs ──> control.rs ──> radio.rs ──> serial radio / grSim
                                    │             │
                                    └──────> recorder.rs (CSV, one row per tick)
console.rs: commands typed at the prompt or replayed from a script file
```

## Running

```powershell
cargo run --release                       # uses small_engine.toml in this folder
cargo run --release -- other.toml --run scripts/square.txt
```

With the real FLIR camera vision (`C:\Projects\vision_system`, started with its
`start_vision.ps1`), use `camera.toml`: it listens on port 10007, where that
project's relay forwards the vision from WSL.

Set `[output] kind = "serial"` and `serial_port` (e.g. `COM3`) for the real
robot, `"grsim"` for a simulator, `"none"` to only watch and record.

Without hardware, start the pretend robot in another terminal; it takes the
grSim commands and publishes vision of itself:

```powershell
cargo run --example fake_robot
```

## Debug screen

Starting the executable opens a window (egui) showing the field with the
robot, its heading, the ball and the current target, plus the pose and mode.
The **Record** button starts / stops a recording, same as `rec` / `rec stop`; type a
name in the field next to it first (Enter also starts), or leave it empty for `rec_<unix time>`.
**Open script** picks a `.rhai` file; **Play** / **Stop** run and abort it, and
**Reload** re-reads the file from disk and restarts it. If the script declares parameters, a
**Script parameters** window (also the **Params** button) shows one field per
parameter: a number box (with its range), a checkbox or a dropdown. Bad or
missing values are marked in red and the script is not started until they are
fixed. **Manual** (or the M key) drives the robot from the keyboard, also without vision (like `pilotar`): W/S forward/back,
A/D left/right, Q/E turn left/right, at the speeds set next to it; releasing the
keys stops it, and it stops by itself within 0.25 s if the window stalls. **Radio** opens a small window to pick the output (serial port and baud,
grSim address, or none) and apply it live, and the **radio id** (0-5, the switches on the robot board). In the **Vision** panel, **Track** next to a robot makes it the one vision follows (team and pattern id), like clicking a robot in the Sysmic `pilotar` tool. **Vision** sets the multicast group,
port and network card (applied live; if the new socket cannot open, the old one
is kept and the error is shown) and lists every robot in the feed (team, id,
position, camera, age), with ours highlighted, plus whether packets are
arriving: use it to check the vision data before driving. **Filter** turns the velocity
Kalman filter on/off and tunes it. Closing the window stops the engine (robot left still). Set `screen = false`
to run without it; the console works either way.

## Commands

Units are metres, seconds and radians.

| Command | Does |
|---|---|
| `stop` / `s` | stop now; also aborts a running script |
| `vel vx vy w [secs]` | open-loop velocity, robot frame (vx forward, vy left) |
| `drive vx vy w` | manual drive, robot frame, lasts 0.25 s (repeat to keep going); the only command that works without vision |
| `wvel vx vy w [secs]` | open-loop velocity, world frame |
| `goto x y [theta]` | drive to a point (and heading) |
| `path x1 y1 x2 y2 ...` | drive through points |
| `square side` / `turn theta` | square from the current position / turn in place |
| `kick`, `dribble 0-7` | kicker and dribbler |
| `set key value` | change a `[control]` limit or gain live |
| `rec [name]`, `rec stop` | start / stop recording |
| `status` | pose, velocity, mode, vision counters |
| `run file` | run a script; scripts can also `wait secs` and `waitidle` |
| `id [n \| radio team vision]` | show / change the robot driven: `id 2 blue 5` = radio id 2 (base station slot, 0-5 with serial), vision blue 5; `id n` = both n, same team. Stops the old one, any script and the recording first |
| `radio [none \| grsim [addr] \| serial port [baud]]` | show / change the output live (robot is stopped first) |
| `vision [group port [iface]]` | show the feed and every robot seen / listen on another group, port, card |
| `kf [on \| off \| q_pos r_pos q_theta r_theta]` | show / tune the velocity filter |
| `rhai file [-- name=value ...]` | run a [Rhai](https://rhai.rs) script with parameters (below) |

Scripts make test runs repeatable: see [scripts/square.txt](scripts/square.txt).

## Rhai scripts

`rhai scripts/square.rhai` opens the file and runs it in its own thread. The
script sends the same commands as the console, so all limits and safety
checks apply. A typed `stop` aborts it; the robot is stopped when it ends.

| Function | Does |
|---|---|
| `vel(vx, vy, w)` | velocity, robot frame (m/s, rad/s), held until changed |
| `wvel(vx, vy, w)` | velocity, world frame |
| `stop()` | zero velocity |
| `wait(secs)` | sleep |
| `pose()` | `#{seen, x, y, theta, vx, vy, omega}` from vision |
| `time()` | seconds since the script started |
| `record()` | start a recording named `<script>_<unix time>` |
| `record(name)` | start a recording with that name |
| `record_stop()` | stop the recording |

A recording a script started is stopped when the script ends or is aborted
(unless you typed `rec` / `rec stop` in between, which takes it over).

See [scripts/square.rhai](scripts/square.rhai).

### Parameters

A script declares its parameters in `fn params()`, an array of maps. The
debug screen turns them into input fields; on the console they are given after
`--`. The script reads them from the constant map `args`:

```rust
fn params() {
    [
        #{ name: "radius", type: "float", value: 0.5, min: 0.15, max: 3.0, help: "m" },
        #{ name: "direction", type: "choice", options: ["ccw", "cw"], value: "ccw" },
        #{ name: "face_center", type: "bool", value: true },
    ]
}
wvel(args.radius, 0, 0);
```

| Key | |
|---|---|
| `name` | required, no spaces |
| `type` | `float` (default), `int`, `bool`, `choice` |
| `options` | allowed values of a `choice` |
| `value` | optional default (`default` is a reserved word in Rhai); without it the value must be given |
| `min`, `max` | optional range of a number |
| `help` | optional tooltip |

Values are checked before the script starts (missing, not a number, out of
range, not an option, unknown name); a bad value is reported and the script
does not run.

### Example: orbit

[scripts/orbit.rhai](scripts/orbit.rhai) circles a point while facing it.
It first drives to the nearest point of the circle, then orbits for `turns`
revolutions (0 = until Stop). The comments at the top explain the math.

- Screen: **Open script** -> `orbit.rhai`, fill in the fields, **Play** (or **Run**).
- Console: `rhai scripts/orbit.rhai -- center_x=1 center_y=0 radius=0.6 direction=cw speed=0.4 turns=3`

| Parameter | Default | |
|---|---|---|
| `center_x`, `center_y` | 0, 0 | centre, m (world) |
| `radius` | 0.5 | m, 0.15-3 |
| `direction` | `ccw` | `ccw` or `cw` |
| `speed` | 0.5 | m/s along the circle |
| `turns` | 2 | revolutions, 0 = until Stop |
| `face_center` | true | false keeps the start heading |

### System identification tests

[scripts/sysid/](scripts/sysid/) holds one script per test. Each one records
itself (`recordings/<script>_<unix time>.csv`, stopped when it ends). For tests 1-3
raise the limits first so the steps reach the robot:
`set max_accel 50`, `set max_speed 2` (set them back after). Tests 1-3 drive
back to the start pose between steps, so the robot stays in a small area.

| Script | Commands | Gives |
|---|---|---|
| `0_still.rhai` | zero for `duration` (10 s) | vision noise, creep (printed at the end) |
| `1_delay.rhai` | steps 0 -> +-`amp` (1 m/s) -> 0, `reps` (10) per axis, vx then vy | delay tau per axis |
| `2_stair_vx.rhai` | vx at +-0.1 0.2 0.3 0.5 0.8 1.0 1.5 `max` (2), 1 s each | vx gain, saturation, coupling |
| `3_stair_vy.rhai` | same on vy | vy gain, saturation, coupling |

[analysis/stair.ipynb](analysis/stair.ipynb) analyses a staircase recording
(set `FILES` and `AXIS` at the top): data checks, robot-frame velocities,
per-step delay / rise / overshoot / stop, plateau table, gain and coupling
plots, and a summary of the numbers to write down.

```
uv run --python 3.12 --with jupyter,pandas,matplotlib jupyter lab analysis/stair.ipynb
```

## Safety

- The robot is commanded to zero when vision has not seen it for
  `vision.timeout` seconds (it resumes when seen again).
  Exception: manual driving (`drive`, the window's Manual mode) goes on
  blind, in the robot frame, within the speed and acceleration limits, and
  stops by itself 0.25 s after the last key; the field-limit check needs
  vision, so watch the robot.
- Targets outside the field limits are refused; a robot that leaves them is
  stopped.
- Every command passes through the `max_speed` / `max_accel` / `max_omega` /
  `max_alpha` limits, in the robot frame.
- Ctrl+C and `quit` send zero velocity before exiting.

## Recordings

`recordings/<name>.csv` plus `<name>.meta.toml` (robot, rate, limits). Spaces and
other odd characters in the name become `_`, and a name already used gets `_2`,
`_3`, ... so nothing is overwritten. One row
per control tick:

Empty cells mean "not available this tick". Units: m, s, rad.

| Column | Unit | Meaning |
|---|---|---|
| `time` | s | time since small_engine started (local clock) |
| `seen` | 0/1 | 1 if vision saw our robot within `[vision] timeout`; when 0 the next 9 columns are empty |
| `t_capture` | s | SSL-Vision capture timestamp of the detection |
| `frame` | - | SSL-Vision frame number |
| `confidence` | 0-1 | SSL-Vision detection confidence |
| `x`, `y` | m | measured position, world frame |
| `theta` | rad | measured heading, world frame (0 = +x, CCW positive) |
| `vx`, `vy` | m/s | velocity, world frame: Kalman filter estimate (raw finite differences when the filter is off) |
| `omega` | rad/s | angular velocity, same estimate |
| `cmd_vx` | m/s | command sent this tick, **robot frame**, forward (after limits) |
| `cmd_vy` | m/s | command sent this tick, **robot frame**, left (after limits) |
| `cmd_omega` | rad/s | command sent this tick, CCW positive (after limits) |
| `mode` | - | controller mode: `idle`, `local_vel` (`vel`), `world_vel` (`wvel`), `path` (`goto`/`path`/`square`/`turn`) |
| `ball_x`, `ball_y` | m | ball position, world frame (most confident detection); empty if not seen |

The `.meta.toml` holds `unix_start`, `robot_id`, `team`, `rate_hz`, `output`
the limits `max_speed`, `max_accel`, `max_omega`, `max_alpha` and the Kalman
settings `kf_*` at the start of the recording.

## Velocity filter

`vx`, `vy`, `omega` come from a small Kalman filter: a constant-velocity model
on each of x, y, theta, corrected by every vision detection. The pose itself
stays the raw measurement. Settings are in `[vision.kalman]` and can be changed
live with the **Filter** panel or `kf`:

| Key | Unit | Effect |
|---|---|---|
| `enabled` | | off = raw finite differences |
| `q_pos`, `q_theta` | m/s², rad/s² | how hard the robot can accelerate: higher follows changes faster, noisier |
| `r_pos`, `r_theta` | m, rad | vision noise: higher is smoother, more lag |

## Radio frame

The serial output speaks the Sysmic base station protocol
(`Base-Station-SSL`, robot-firmware `main`), the same bytes as its `bsctl` tool:

- **Link:** 460800 baud, 8N1. One 30-byte command per tick, written in a
  single write; the base station separates commands by the pause between them,
  so keep `rate_hz` at about 60 (at most ~70 Hz for robot 5 to get its reply slot).
- **Command:** 6 slots of 5 bytes, robots 0-5 in order. Ours carries the
  command; the others get stop (only their id in byte 0).

| Byte | Bits |
|---|---|
| 0 | id(3) \| dribbler 0-6 (3) \| kick(1) \| 0 |
| 1-3 | sign(1) \| low 7 bits of \|vx\|, \|vy\|, \|w\| |
| 4 | high bits of \|vx\|(2) \| \|vy\|(2) \| \|w\|(4) |

  Values are x100 and rounded (cm/s, crad/s), sign bit apart: vx, vy up to
  ±5.11 m/s, w up to ±20.47 rad/s. The robot itself scales |v| down to 2.5 m/s
  and stops its motors after 200 ms without commands.
- **Radio id vs vision id:** the radio id (0-5) is set by the switches on the
  robot board and picks its 5-byte slot; vision knows the robot by its team
  and pattern id (0-15), which need not match. Set them apart with
  `id <radio> <team> <vision>` (or `radio_id` in the config). The engine only
  sends motion while vision sees the tracked robot: with the wrong team or
  pattern id the robot gets stop every tick and never moves (the top bar says
  "... not seen: holding still"). Real SSL-Vision publishes on port 10006.
- **Telemetry:** each robot that hears a command answers 32 bytes,
  2·(id+1) ms later: byte 0 = id<<5 | ball, bytes 1-2 = ball sensor range in mm,
  then zeros, or v2 (byte 3 = 0xA5, byte 4 = command valid | motors on, byte 31
  = XOR of bytes 0-30), or v3 (byte 3 = 0xA6, adds the gyro in bytes 5-6,
  rad/s x1000). The engine reads it every tick; the **Radio** window and
  `radio` list each robot that answered (replies, age, ball, command/motors).
  No replies means no robot hears the base station: check power, id switches
  (0-5) and that robots and base station run the same firmware (CRC, channel).
