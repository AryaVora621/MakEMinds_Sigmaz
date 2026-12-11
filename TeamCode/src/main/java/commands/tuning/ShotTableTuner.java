package commands.tuning;

import robot.HardwareNames;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.ArrayList;
import java.util.List;

import commands.autonomous.AutoDrivebase;
import commands.field.Alliance;
import commands.subsystems.drivebase.Drivebase;
import commands.subsystems.flywheel.Flywheel;
import commands.subsystems.flywheel.FlywheelTunables;
import commands.subsystems.gate.Gate;
import commands.subsystems.grouped_subsystems.intake_transfer.IntakeTransfer;
import commands.subsystems.grouped_subsystems.shooter.AimAssist;
import commands.subsystems.grouped_subsystems.shooter.ShooterTunables;
import commands.subsystems.grouped_subsystems.shooter.ShotAiming;
import commands.subsystems.grouped_subsystems.shooter.ShotTable;
import commands.teleop.TeleOpTunables;

/**
 * TUNE 10: shot table (distance -> flywheel RPM). Do this last: it needs the drivetrain, odometry and flywheel
 * working (Tunes 01-05, 08, 09 and the Pedro localization tuning), and uses the intake / transfer / gate to feed if
 * they are fitted. KEEP CLEAR OF THE WHEEL.
 *
 * You drive to a spot, set the RPM by hand, shoot, and when the shots land you press Y to record
 * (distance, RPM). The screen builds the two arrays to paste into ShooterTunables.
 *
 * INIT, gamepad 1:   X = BLUE alliance, B = RED alliance (which hive to measure the distance to)
 *   Place the robot at the TeleOpTunables.FALLBACK_* pose before PLAY: distances are only right if the pose is.
 *
 * RUN, gamepad 1:
 *   left stick / right stick X    drive, strafe / turn
 *   hold left trigger             aim: the chassis turns to face the raised cell (uses the Tune 09 gains)
 *   A / B                         flywheel on / off
 *   D-pad up / down               RPM +/- 50          D-pad right / left   RPM +/- 250
 *   hold right trigger            feed (intake + transfer forward, gate open) once the flywheel is at speed
 *   right bumper / left bumper    intake + transfer forward / backward (to load balls; the gate is not opened).
 *                                 The gate servo does not move at all until the first feed.
 *   Y                             RECORD this (distance, RPM) as a table row
 *   X                             delete the last recorded row
 *   BACK                          the hive tipped: aim at / measure to the other cell
 *
 * How to tune: stand at 4 or 5 distances from near to far. At each, find the RPM that scores 10 of 10, then
 * press Y. Paste the two "SET ..." lines into ShooterTunables and set SHOT_SOURCE = ShotSource.TABLE.
 */
@TeleOp(name = "Tune 10: Shot Table (distance vs rpm)", group = "Tuning")
public class ShotTableTuner extends TuningOpMode {
    @Override
    public void runOpMode() {
        boolean driveOk = driveAndOdometryPresent();
        boolean flywheelOk = device(DcMotorEx.class, HardwareNames.FLYWHEEL, "flywheel motor A") != null;
        if (!driveOk || !flywheelOk) {
            idleShowingMissing("Tune 10 needs the drive motors, the Pinpoint and the flywheel:");
            return;
        }
        Pose start = new Pose(TeleOpTunables.FALLBACK_X_IN, TeleOpTunables.FALLBACK_Y_IN, TeleOpTunables.FALLBACK_HEADING_RAD);
        AutoDrivebase auto = new AutoDrivebase(hardwareMap, start);
        Drivebase drive = new Drivebase(hardwareMap);      // after the follower so its motor setup wins
        Flywheel fw = new Flywheel(hardwareMap);
        // Optional feeder parts.
        boolean hasIntake = hardwareMap.tryGet(DcMotorEx.class, HardwareNames.INTAKE) != null;
        boolean hasTransfer = hardwareMap.tryGet(DcMotorEx.class, HardwareNames.TRANSFER) != null;
        IntakeTransfer feeder = hasIntake || hasTransfer ? new IntakeTransfer(hardwareMap, hasIntake, hasTransfer) : null;
        Gate gate = null;
        try {
            gate = new Gate(hardwareMap);
        } catch (RuntimeException e) {
            gate = null;
        }

        Alliance alliance = Alliance.BLUE;
        boolean farCellUp = true;
        telemetry.setMsTransmissionInterval(50);
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            telemetry.addData("alliance (X = blue, B = red)", alliance);
            telemetry.addData("PLACE THE ROBOT AT (x, y, deg)", "%.1f, %.1f, %.0f   (TeleOpTunables.FALLBACK_*)",
                    start.getX(), start.getY(), Math.toDegrees(start.getHeading()));
            telemetry.addData("feeder", feeder == null ? "no intake/transfer motor found: feed balls by hand"
                    : gate == null ? "intake/transfer found, no gate servo" : "intake/transfer and gate found");
            telemetry.addLine("Press PLAY. KEEP CLEAR OF THE WHEEL.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        Edge up = new Edge(), down = new Edge(), left = new Edge(), right = new Edge(), y = new Edge(), x = new Edge(),
                back = new Edge();
        List<TuningMath.TableRow> rows = new ArrayList<>();
        boolean spin = false;
        double rpm = 3000;
        boolean wasFeeding = false;
        boolean gateUsed = false;

        try {
            while (opModeIsActive()) {
                auto.update();
                Pose p = auto.getPose();
                if (back.rose(gamepad1.back)) farCellUp = !farCellUp;
                double[] db = distanceAndBearing(p.getX(), p.getY(), alliance, farCellUp);
                double distance = db[0];
                double aimErrDeg = TuningMath.wrapDeg(Math.toDegrees(db[1] - p.getHeading()));

                // ---- drive (left trigger = aim) ----
                boolean aiming = gamepad1.left_trigger > 0.5;
                drive.drive(Drivebase.logScale(-gamepad1.left_stick_y), Drivebase.logScale(gamepad1.left_stick_x),
                        aiming ? AimAssist.turnCommand(aimErrDeg) : Drivebase.logScale(gamepad1.right_stick_x));

                // ---- flywheel ----
                if (gamepad1.b) spin = false;
                else if (gamepad1.a) spin = true;
                rpm = TuningMath.adjust(rpm, up.rose(gamepad1.dpad_up), down.rose(gamepad1.dpad_down), 50, FlywheelTunables.MIN_RPM, Flywheel.maxRpm());
                rpm = TuningMath.adjust(rpm, right.rose(gamepad1.dpad_right), left.rose(gamepad1.dpad_left), 250, FlywheelTunables.MIN_RPM, Flywheel.maxRpm());
                fw.setTargetRpm(spin ? rpm : 0);
                fw.update();

                // ---- feed / load ----
                boolean feeding = gamepad1.right_trigger > 0.5 && spin && (fw.atTarget() || wasFeeding);
                wasFeeding = feeding;
                if (feeder != null) {
                    if (feeding) feeder.feed();
                    else if (gamepad1.right_bumper) feeder.forward();
                    else if (gamepad1.left_bumper) feeder.backward();
                    else feeder.stop();
                }
                gateUsed |= feeding;                 // the gate servo is left alone until the first feed
                if (gate != null && gateUsed) {
                    if (feeding) gate.open(); else gate.close();
                    gate.update();
                }

                // ---- record ----
                if (y.rose(gamepad1.y)) rows.add(new TuningMath.TableRow(distance, rpm));
                if (x.rose(gamepad1.x) && !rows.isEmpty()) rows.remove(rows.size() - 1);

                telemetry.addData("alliance / raised cell", "%s / %s (BACK flips)", alliance, farCellUp ? "FAR" : "AUDIENCE");
                telemetry.addData("pose (in, in, deg)", "%.1f, %.1f, %.1f", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
                telemetry.addData("DISTANCE to the cell", "%.1f in", distance);
                telemetry.addData("aim error", "%+.1f deg  %s", aimErrDeg,
                        Math.abs(aimErrDeg) <= ShooterTunables.HEADING_TOLERANCE_DEG ? "AIMED" : "(hold left trigger to aim)");
                telemetry.addData("flywheel", fw.isFaulted() ? "RUN-AWAY GUARD: press B, run Tune 03"
                        : String.format("%s  target %.0f  measured %.0f rpm  %s", spin ? "ON" : "off", rpm, fw.getRpm(), fw.atTarget() ? "AT SPEED" : ""));
                telemetry.addData("feeding", feeding ? "YES" : gamepad1.right_trigger > 0.5 ? "waiting for the flywheel" : "no");
                telemetry.addData("for comparison at this distance", "table now %.0f rpm, physics %s",
                        ShotTable.rpm(distance), physicsRpm(p, alliance, farCellUp));
                telemetry.addLine("---- recorded rows (Y = add this distance + rpm, X = delete last) ----");
                List<TuningMath.TableRow> sorted = TuningMath.sortedByDistance(rows);
                for (TuningMath.TableRow r : sorted) {
                    telemetry.addLine(String.format("   %.0f in -> %.0f rpm", r.distanceIn, r.rpm));
                }
                if (rows.size() >= 2) {
                    telemetry.addData("SET ShooterTunables.TABLE_DISTANCE_IN", "= " + TuningMath.tableLiteral(rows, true));
                    telemetry.addData("SET ShooterTunables.TABLE_RPM", "= " + TuningMath.tableLiteral(rows, false));
                    telemetry.addLine("and SHOT_SOURCE = ShotSource.TABLE");
                } else {
                    telemetry.addLine("Record at least 2 rows (4 or 5 is better), near to far.");
                }
                telemetry.update();
            }
        } finally {
            try { fw.stop(); } catch (RuntimeException ignored) { }
            try { auto.getFollower().breakFollowing(); } catch (RuntimeException ignored) { }
            try { drive.stop(); } catch (RuntimeException ignored) { }
            if (feeder != null) {
                try { feeder.stop(); } catch (RuntimeException ignored) { }
            }
        }
    }

    /** What the ballistic model would ask for here, as text (it may have no solution with placeholder geometry). */
    private static String physicsRpm(Pose p, Alliance alliance, boolean farCellUp) {
        ShotAiming.ShotSource saved = ShooterTunables.SHOT_SOURCE;
        try {
            ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.PHYSICS;
            ShotAiming.Solution s = ShotAiming.solve(p.getX(), p.getY(), p.getHeading(), 0, 0, 0, alliance, farCellUp);
            return s.ok ? String.format("%.0f rpm%s", s.rpm, s.reachable ? "" : " (unreachable)") : "no solution";
        } finally {
            ShooterTunables.SHOT_SOURCE = saved;
        }
    }
}
