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
(`setTargetVelocity`, `setPowers`, `setPosition`) — never a gamepad, a command, or another subsystem.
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

## Controls (gamepad 1, `Petrichor TeleOp`)

| Input | Action |
|---|---|
| Left stick / right stick X | Field-centric drive / turn |
| Options | Reset heading |
| Left trigger (hold) | Intake |
| Right trigger (hold) | Feed the shooter |
| Left bumper (hold) | Eject |
| Right bumper (hold) | Spin flywheel to `SHOOT_VELOCITY`; otherwise it idles at `IDLE_POWER` |
| Square / triangle / cross | Flower low / high / mid (square and triangle are ignored while right bumper is held) |

## Before running on the robot

- **Names** - the hardware config on the Driver Station must have `FL`, `FR`, `BL`, `BR`, `imu`,
  `intake`, `index`, `shooterL`, `shooterR`, `flowerL`, `flowerR`,
  `pinpoint` (type: goBILDA Pinpoint, on an I2C port).
- **Pinpoint** - measure the pod offsets and confirm the pod type and directions in `PinpointConfig`.
  Keep the robot still during init. Pushing it forward must raise x; pushing it left must raise y.
- **Shooter gains** - `ShooterConfig` gains are the old hub PIDF values divided by 32767. The loop
  now runs in our code instead of on the hub, so check them with `opmode/ShooterTuning.java` and
  FTC Dashboard before a match.
