# Biobuzz-hugo

Code for the petrichor robot: command-based, structured like an FRC project. Own mini scheduler in `lib/`
(no FTCLib/SolversLib) — `Subsystem`, `Command`, `CommandScheduler`, `Trigger`/`GamepadButton`.

## Structure

```
Configs.java     hardware names + everything tunable, grouped by subsystem, @Config for Dashboard
lib/             the scheduler framework itself — don't touch unless you're changing how commands run
subsystems/      one class per physical mechanism, owns the hardware
commands/        one class per action, calls subsystem methods
opmode/          TeleOp / Autonomous / tuning OpModes — wiring only
```

## Subsystem (`subsystems/`)

Owns exactly one mechanism's hardware objects (motors, servos, sensors) and nothing else.
Extends `Subsystem`, registers itself automatically. Public methods are small and direct
(`setTargetRpm`, `setPowers`, `setPosition`) — never a gamepad, a command, or another subsystem.
Any closed-loop control (PID, feedforward) lives in `periodic()`, reading gains from `Configs`
every loop so Dashboard edits apply live. Examples: `ShooterSubsystem`,
`IntakeSubsystem`, `FlowerSubsystem`, `DrivetrainSubsystem`.

## Command (`commands/`)

One action, one file. Extends `Command`, declares the subsystem(s) it needs with
`addRequirements(...)` so the scheduler auto-cancels conflicting commands. Implements whichever
of `initialize()/execute()/isFinished()/end()` it needs — one-shot commands only need
`initialize()` and the default `isFinished() = true` (`SetFlowerPosition`); held ones return `false`
and run until the button is released (`RunIntake`, `SetShooterVelocity`).

## Configs.java

Every number or name a student would touch on match day, and nothing else. Grouped into a
nested `*Config` class per subsystem:
- hardware map device names (`public static final String`, never change at runtime)
- PID/PIDF gains (`kP`/`kI`/`kD`/`kF`)
- setpoints and presets (servo positions, motor powers, velocities)
- physical/safety constants (tolerances, strafe correction)

Gains and setpoints stay non-`final` on purpose — `@Config` needs a mutable field to push
Dashboard edits at runtime. Only the device-name strings are `final`.

## OpMode (`opmode/`)

Construct subsystems, bind gamepad buttons to commands via `GamepadButton`/`Trigger`, set
default commands, then loop `CommandScheduler.getInstance().run()`. No control logic, no math —
if you're computing something here, it belongs in a subsystem or command instead.

Run `Petrichor Red` or `Petrichor Blue` to match the alliance. The controls are the same; only the
start position, corners, HIVE and starting CELL differ.

## Controls (gamepad 1)

| Input | Action |
|---|---|
| Left stick / right stick X | Field-centric drive / turn |
| Options | Make the current direction "forward" for driving (Pinpoint x/y are unaffected) |
| Left trigger (hold) | Intake |
| Right trigger (hold) | Feed the shooter |
| Left bumper (hold) | Eject |
| Right bumper (hold) | Spin flywheel to the speed for the current distance (`SHOOT_RPM` while `USE_DISTANCE_TABLE` is off); otherwise it idles at `IDLE_POWER` |
| D-pad up / down | Tell the robot our far / audience-side CELL is the one facing up (press after each tip) |
| Square / triangle / cross | Flower low / high / mid (square and triangle are ignored while right bumper is held) |

## Controls (gamepad 2)

| Input | Action |
|---|---|
| D-pad up | Reset position to our LOADING ZONE corner (red: far side, blue: audience side) |
| D-pad down | Reset position to our GARDEN corner (red: audience side, blue: far side) |

Press only when the robot is still and flush against both walls. It must face away from the audience on
red and toward the audience on blue, which is to the drivers' left on both.
Telemetry shows the last reset. Driving "forward" doesn't change (that is Options on gamepad 1).

## Before running on the robot

- **Names** - the hardware config on the Driver Station must have `FL`, `FR`, `BL`, `BR`, `imu`,
  `intake`, `index`, `shooterL`, `shooterR`, `flowerL`, `flowerR`,
  `pinpoint` (type: goBILDA® Pinpoint Odometry Computer, on I2C port 1).
- **Pinpoint** - measure the pod offsets (cm) and confirm the pod directions in `PinpointConfig`.
  Keep the robot still during init. In `Petrichor Red` with start heading 0,
  pushing it forward must raise x and pushing it left must raise y (blue is the opposite).
- **Corner resets** - square the robot in each red corner, measure from its center to both walls, and
  set each `*_CORNER_X_CM` / `*_CORNER_Y_CM` in `FieldConfig` to 179 minus that (then add the sign).
  The defaults assume an 18 in robot. Everything in `FieldConfig` is a RED value; blue is worked out from it.
- **Heading** - driving uses the Pinpoint and switches to the hub IMU if it stops responding.
  Telemetry shows the source. Init with the robot facing "forward", or press Options after starting.
- **Shooter speed by distance** - tune `kF`/`kP` first, then log shots with `Shooter Tuning` (cross
  spins, right bumper feeds, D-pad up/down +/-100 RPM, right/left +/-20) in the
  [shot sheet](https://docs.google.com/spreadsheets/d/16r7nB4t3MRqlgbPGWhj7yAOsCVtey_WXoxzIo6dWu1I/edit).
  Paste the two lines from its Code tab into `ShooterConfig`, fill in `FieldConfig`, check the distance
  in TeleOp telemetry against a tape measure, then set `USE_DISTANCE_TABLE = true`.
- **Shooter gains** - both motors drive one flywheel, so one loop averages the two encoders and sends
  both motors the same power. Speeds are motor RPM (28 ticks per turn). The gains are the old hub PIDF
  values converted to RPM; check them with `opmode/ShooterTuning.java` and FTC Dashboard before a
  match. The left and right encoder readings should be nearly equal and both positive.
