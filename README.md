# MakEMinds_Sigmaz

FTC robot code for the BIOBUZZ (2026-27) season, built on the FTC SDK and Pedro Pathing. The robot has a
mecanum drivebase (Pedro Pathing, Pinpoint odometry), an intake motor, a transfer motor, a flower mechanism,
a lane gate with a colour sensor, and a shooter (two-motor flywheel, turret on two Axon servos, fixed launch
angle, no hood) that aims with a ballistic solver instead of a lookup table (a measured table is kept as an
alternative). The repo also contains `field_sim/`, a 3D field simulator that uses the same shot physics as the
robot code.

## Requirements

| Tool | Version |
|---|---|
| FTC SDK | 11.0.0 |
| Pedro Pathing | 2.1.0 (`com.pedropathing:ftc`) |
| Panels | 1.0.6 (`com.bylazar:fullpanels`) |
| Android Gradle Plugin | 8.7.0 |
| Gradle (wrapper) | 8.9 |
| JDK | 17 (to run Gradle) |
| IDE | Android Studio (version not pinned in the repo) |

Other build settings (`build.common.gradle`): compileSdk 34, minSdk 24, targetSdk 28, Java 1.8 source level.
Python 3 is only needed for `field_sim`.

## Setup, build, deploy

1. Clone the repo and open the root folder in Android Studio. Let Gradle sync (needs network the first time for
   the FTC, Pedro, Panels and JUnit artifacts).
2. Build: `gradlew assembleDebug` (Windows) or `./gradlew assembleDebug`.
3. Deploy: connect the Control Hub (USB or Wi-Fi ADB), select the `TeamCode` run configuration, and press Run.
4. On the Driver Station, pick an OpMode from the list below.

## Unit tests

Plain JUnit 4 tests in `TeamCode/src/test/java` (no robot or Android runtime needed):

```
gradlew :TeamCode:testDebugUnitTest        # Windows
./gradlew :TeamCode:testDebugUnitTest      # macOS / Linux
```

They cover the shot solver (including golden values from the simulator's JavaScript solver), motion profiles,
field constants, turret aiming math, ball sensing, intake/transfer logic and the Axon servo math.

## OpModes

| Name | Group | Class |
|---|---|---|
| Red TeleOp | TeleOp | `commands.teleop.RedTeleOp` |
| Blue TeleOp | TeleOp | `commands.teleop.BlueTeleOp` |
| Red Solo TeleOp (one driver) | TeleOp | `commands.teleop.RedSoloTeleOp` |
| Blue Solo TeleOp (one driver) | TeleOp | `commands.teleop.BlueSoloTeleOp` |
| Red / Blue Park Auto | Auto | `commands.autonomous.routes` (drive to the loading zone) |
| Red / Blue One, Two, Three Tip Auto | Auto | `commands.autonomous.routes` (poses and timings in `RouteTunables`; untested on a robot) |
| Pollen Nectar Switch Tester | Test | `commands.teleop.PollenNectarTester` (find the carriage servo positions) |
| Drivetrain Test | Test | `commands.teleop.DrivetrainTest` (spin one wheel at a time to check motor directions) |
| Tuning | Pedro Pathing | `pedroPathing.Tuning` (Pedro tuning menu) |
| Demo: Pinpoint Dashboard | Demo | `commands.teleop.demo.PinpointDashboard` (live pose, velocity, status; moves nothing) |
| Demo: Drive Square | Demo | `commands.teleop.demo.DriveSquareDemo` (24 in square on Pinpoint feedback, low power, aborts if the pose does not change) |
| Demo: Turret Sweep | Demo | `commands.teleop.demo.TurretSweepDemo` (rate-limited sweep inside the turret limits) |
| Demo: Flywheel Spin | Demo | `commands.teleop.demo.FlywheelSpinDemo` (ramp to a dpad-chosen rpm, shows each motor's rpm) |
| Demo: Showcase | Demo | `commands.teleop.demo.ShowcaseDemo` (A runs a 12 s turret + flywheel show with the pose on screen) |

Demo OpModes: B always stops, missing devices show "NOT FOUND" instead of crashing, D-pad adjusts the cap. Controls are in each class header.

## Settings

Each subsystem has its own `<Name>Tunables.java` next to its code (config names, directions, powers, angles,
limits, gains, timings). Fields have units, and `PLACEHOLDER` marks values still to be measured on the robot.
Changing a value needs a rebuild and redeploy.

### Turning subsystems on and off

Set `ENABLED` in that subsystem's Tunables file. A switched-off subsystem is never constructed, its hardware is
not required in the robot configuration, and its field in `Robot` is `null`.

| Switch | Default | Needs |
|---|---|---|
| `DrivetrainTunables` | on | |
| `OdometryTunables` | on | drivetrain |
| `IntakeTunables`, `TransferTunables` | on | |
| `FlywheelTunables`, `TurretTunables` | on | odometry (not needed by the bench demo OpModes) |
| `FlowerMechTunables`, `GateTunables`, `LimelightTunables` | on | |
| `PollenNectarTunables` | off | measured positions (use the tester) |

The demo and test OpModes obey the switches too. The Pedro `Tuning` OpModes do not.

Not in a Tunables file: Pedro follower tuning stays in `pedroPathing/Constants.java`, field geometry in
`commands/field/FieldConstants.java`, the motion-profile classes keep their own constants, and the flywheel safety
ceiling `Flywheel.HARD_MAX_RPM` is final in code on purpose.

## Field simulator (`field_sim/`)

A browser-based 3D/2D model of the field and robot. Setup (first time):

```
cd field_sim
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt     # Windows
.venv/bin/python -m pip install -r requirements.txt             # macOS / Linux
```

Run:

```
.venv\Scripts\python.exe run_sim.py     # Windows
.venv/bin/python run_sim.py             # macOS / Linux
```

This serves `http://127.0.0.1:8780` and opens the browser. Flags: `--port` (default 8780), `--host` (default
127.0.0.1), `--no-browser`, and `--export` (rebuild `web/data` from `data/field_model`). See `field_sim/README.md`
for controls. The robot-to-sim bridge has been removed from TeamCode, so the robot no longer posts its state to the sim.

## Project structure (`TeamCode/src/main/java`)

- `robot`: `Robot` (builds the enabled subsystems), `Lineup` (decides what is enabled), `HardwareCheck`,
  `RobotTunables`. `Robot.stop()` at the end of an autonomous saves the pose; `TwoPlayerTeleOp` starts from it once.
- `commands.subsystems.<name>`: `drivebase`, `odom_pods`, `intake`, `transfer`, `flywheel`, `turret`,
  `flower_mech`, `gate`, `limelight`, and `servo` (shared Axon servo code). Each has its Tunables file.
- `commands.subsystems.grouped_subsystems`: `intake_transfer`, and `shooter` (`Shooter`, `ShotSolver`, `ShotTable`,
  `ShooterTunables`).
- `commands.autonomous`: `AutoDrivebase`, `AutoAim` / `AutoAimStep`, and their Tunables files.
- `commands.autonomous.motion_profiling`: drive motion profiles.
- `commands.field`: `Alliance` and `FieldConstants`.
- `commands.teleop`: `AllianceTeleOp` (shared startup), `TwoPlayerTeleOp`, `SoloTeleOp`, the Red/Blue versions of both, `DrivetrainTest`, `TeleOpTunables`, and the `demo` OpModes.
- `pedroPathing`: Pedro `Constants` and the `Tuning` OpMode.

## License

See `LICENSE`.
