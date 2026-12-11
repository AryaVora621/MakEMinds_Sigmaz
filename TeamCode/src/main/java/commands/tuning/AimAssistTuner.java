package commands.tuning;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import commands.autonomous.AutoDrivebase;
import commands.field.Alliance;
import commands.subsystems.drivebase.Drivebase;
import commands.subsystems.grouped_subsystems.shooter.AimAssist;
import commands.subsystems.grouped_subsystems.shooter.ShooterTunables;
import commands.teleop.TeleOpTunables;

/**
 * TUNE 09: TeleOp aim assist. The shooter is fixed to the chassis, so the robot aims by turning. While the aim
 * button is held in TeleOp the chassis turns to face the raised hive cell; this OpMode tunes how it does that.
 * Needs only the drivetrain and the Pinpoint (run Tunes 01 and 08 first). The robot turns on the floor: give it room.
 *
 * INIT, gamepad 1:   X = BLUE alliance, B = RED alliance
 *   Place the robot at the TeleOpTunables.FALLBACK_* pose before PLAY (only so the hive is in the right direction).
 *
 * RUN, gamepad 1:
 *   left stick / right stick X    drive, strafe / turn
 *   hold left trigger (or A)      AIM: the chassis turns to the raised cell
 *   D-pad up / down               AIM_KP +/- 0.002          (turn power per degree of error)
 *   D-pad right / left            AIM_MIN_POWER +/- 0.01    (smallest power that still turns the robot)
 *   right / left bumper           AIM_MAX_POWER +/- 0.05
 *   Y / X                         AIM_DEADBAND_DEG +/- 0.25
 *   BACK                          aim at the other cell (a quick way to make a big turn to test)
 *
 * How to tune:
 *   1. Find AIM_MIN_POWER first: point the robot a few degrees off, hold aim. If it does not move at all, raise it;
 *      if it twitches back and forth around the target, lower it (or widen the deadband a little).
 *   2. Turn the robot about 90 degrees away, hold aim. Raise AIM_KP until it gets there quickly; if it swings past
 *      and comes back ("overshoots" counts up), lower AIM_KP or AIM_MAX_POWER.
 *   3. Aim is good when "settled in" is short and overshoots stay at 0 or 1.
 * Changes take effect at once and last until the app restarts; type the "SET ..." lines into ShooterTunables.
 */
@TeleOp(name = "Tune 09: Aim Assist", group = "Tuning")
public class AimAssistTuner extends TuningOpMode {
    /** The error must stay inside the tolerance this long to count as settled. */
    private static final double SETTLE_HOLD_S = 0.3;

    @Override
    public void runOpMode() {
        if (!driveAndOdometryPresent()) {
            idleShowingMissing("Tune 09 needs the drive motors and the Pinpoint:");
            return;
        }
        Pose start = new Pose(TeleOpTunables.FALLBACK_X_IN, TeleOpTunables.FALLBACK_Y_IN, TeleOpTunables.FALLBACK_HEADING_RAD);
        AutoDrivebase auto = new AutoDrivebase(hardwareMap, start);
        Drivebase drive = new Drivebase(hardwareMap);      // after the follower so its motor setup wins

        Alliance alliance = Alliance.BLUE;
        boolean farCellUp = true;
        telemetry.setMsTransmissionInterval(50);
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            telemetry.addData("alliance (X = blue, B = red)", alliance);
            telemetry.addData("PLACE THE ROBOT AT (x, y, deg)", "%.1f, %.1f, %.0f   (TeleOpTunables.FALLBACK_*)",
                    start.getX(), start.getY(), Math.toDegrees(start.getHeading()));
            telemetry.addLine("Press PLAY. The robot turns when you hold the left trigger: give it room.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        Edge up = new Edge(), down = new Edge(), left = new Edge(), right = new Edge(), lb = new Edge(), rb = new Edge(),
                x = new Edge(), y = new Edge(), back = new Edge();
        ElapsedTime clock = new ElapsedTime();
        boolean wasAiming = false;
        double aimStartS = 0, inTolSinceS = Double.NaN, settledS = Double.NaN, startErr = 0;
        int overshoots = 0;
        double lastSign = 0;

        try {
            while (opModeIsActive()) {
                auto.update();
                Pose p = auto.getPose();
                if (back.rose(gamepad1.back)) farCellUp = !farCellUp;

                ShooterTunables.AIM_KP = TuningMath.adjust(ShooterTunables.AIM_KP, up.rose(gamepad1.dpad_up), down.rose(gamepad1.dpad_down), 0.002, 0, 0.2);
                ShooterTunables.AIM_MIN_POWER = TuningMath.adjust(ShooterTunables.AIM_MIN_POWER, right.rose(gamepad1.dpad_right), left.rose(gamepad1.dpad_left), 0.01, 0, 0.5);
                ShooterTunables.AIM_MAX_POWER = TuningMath.adjust(ShooterTunables.AIM_MAX_POWER, rb.rose(gamepad1.right_bumper), lb.rose(gamepad1.left_bumper), 0.05, 0.1, 1);
                ShooterTunables.AIM_DEADBAND_DEG = TuningMath.adjust(ShooterTunables.AIM_DEADBAND_DEG, y.rose(gamepad1.y), x.rose(gamepad1.x), 0.25, 0, 10);

                double[] db = distanceAndBearing(p.getX(), p.getY(), alliance, farCellUp);
                double errDeg = TuningMath.wrapDeg(Math.toDegrees(db[1] - p.getHeading()));
                boolean aiming = gamepad1.left_trigger > 0.5 || gamepad1.a;
                double turn = aiming ? AimAssist.turnCommand(errDeg) : Drivebase.logScale(gamepad1.right_stick_x);
                drive.drive(Drivebase.logScale(-gamepad1.left_stick_y), Drivebase.logScale(gamepad1.left_stick_x), turn);

                // ---- how well did this aim go ----
                double now = clock.seconds();
                boolean inTol = Math.abs(errDeg) <= ShooterTunables.HEADING_TOLERANCE_DEG;
                if (aiming && !wasAiming) {
                    aimStartS = now;
                    startErr = errDeg;
                    settledS = Double.NaN;
                    inTolSinceS = Double.NaN;
                    overshoots = 0;
                    lastSign = Math.signum(errDeg);
                }
                if (aiming) {
                    double sign = Math.abs(errDeg) > ShooterTunables.AIM_DEADBAND_DEG ? Math.signum(errDeg) : 0;
                    if (sign != 0 && lastSign != 0 && sign != lastSign) overshoots++;   // swung through to the other side
                    if (sign != 0) lastSign = sign;
                    if (inTol) {
                        if (Double.isNaN(inTolSinceS)) inTolSinceS = now;
                        if (Double.isNaN(settledS) && now - inTolSinceS >= SETTLE_HOLD_S) settledS = inTolSinceS - aimStartS;
                    } else {
                        inTolSinceS = Double.NaN;
                    }
                }
                wasAiming = aiming;

                telemetry.addData("alliance / raised cell", "%s / %s (BACK flips)", alliance, farCellUp ? "FAR" : "AUDIENCE");
                telemetry.addData("pose (in, in, deg)", "%.1f, %.1f, %.1f", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
                telemetry.addData("AIM ERROR", "%+.1f deg  %s", errDeg, inTol ? "AIMED" : "");
                telemetry.addData("aim assist", aiming ? String.format("ON, turn power %+.2f", turn) : "off (hold left trigger)");
                telemetry.addData("last aim", "from %+.0f deg, settled in %s, overshoots %d", startErr,
                        Double.isNaN(settledS) ? "(not yet)" : String.format("%.2f s", settledS), overshoots);
                telemetry.addLine("---- type these into ShooterTunables ----");
                telemetry.addData("SET AIM_KP (D-pad up/down)", "= %.3f", ShooterTunables.AIM_KP);
                telemetry.addData("SET AIM_MIN_POWER (D-pad left/right)", "= %.2f", ShooterTunables.AIM_MIN_POWER);
                telemetry.addData("SET AIM_MAX_POWER (bumpers)", "= %.2f", ShooterTunables.AIM_MAX_POWER);
                telemetry.addData("SET AIM_DEADBAND_DEG (X / Y)", "= %.2f   (tolerance to fire: %.1f deg)",
                        ShooterTunables.AIM_DEADBAND_DEG, ShooterTunables.HEADING_TOLERANCE_DEG);
                if (ShooterTunables.AIM_DEADBAND_DEG >= ShooterTunables.HEADING_TOLERANCE_DEG) {
                    telemetry.addLine("!! The deadband is not smaller than HEADING_TOLERANCE_DEG: the robot may stop turning before it counts as aimed.");
                }
                telemetry.update();
            }
        } finally {
            try { auto.getFollower().breakFollowing(); } catch (RuntimeException ignored) { }
            try { drive.stop(); } catch (RuntimeException ignored) { }
        }
    }
}
