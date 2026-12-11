package commands.tuning;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

import commands.field.Alliance;
import commands.subsystems.drivebase.Drivebase;
import commands.subsystems.grouped_subsystems.shooter.ShooterTunables;
import commands.subsystems.grouped_subsystems.shooter.ShotAiming;
import commands.teleop.TeleOpTunables;
import robot.HardwareCheck;
import robot.Robot;

/**
 * TUNE 11: calibrate PHYSICS shots (RPM_SCALE and LATENCY_S). It runs the same Robot code as a match, so what
 * scores here scores in TeleOp. Do it after the flywheel, gate, odometry and aim assist are tuned, and after
 * FIXED_LAUNCH_ELEVATION_DEG, EXIT_HEIGHT_IN and WHEEL_RADIUS_IN hold measured values. KEEP CLEAR OF THE WHEEL.
 *
 * INIT, gamepad 1:   X = BLUE alliance, B = RED alliance.
 *   Place the robot at the TeleOpTunables.FALLBACK_* pose before PLAY: distances are only right if the pose is.
 *
 * RUN, gamepad 1:
 *   left stick / right stick X    drive, strafe / turn
 *   hold left trigger             aim at the cell on your side of the field
 *   A / B                         flywheel on / off
 *   hold right trigger            feed once the flywheel is at speed and the robot is aimed
 *   right / left bumper           intake + transfer forward / backward
 *   D-pad up / down               RPM_SCALE +/- 0.02   (balls fall short: up. balls go long: down)
 *   D-pad right / left            LATENCY_S +/- 0.01   (only for shooting while driving: leading too little: right)
 *
 * Calibrate RPM_SCALE standing still first, at a middle distance, then check a near and a far one. Type the two
 * "SET ..." lines into ShooterTunables.
 */
@TeleOp(name = "Tune 11: Physics Shot Calibration", group = "Tuning")
public class PhysicsShotTuner extends TuningOpMode {
    @Override
    public void runOpMode() {
        List<String> absent = HardwareCheck.missing(hardwareMap);
        for (String m : absent) {
            note(m);
        }
        if (anyMissing()) {
            idleShowingMissing("Tune 11 needs the whole robot configured:");
            return;
        }
        Pose start = new Pose(TeleOpTunables.FALLBACK_X_IN, TeleOpTunables.FALLBACK_Y_IN,
                TeleOpTunables.FALLBACK_HEADING_RAD);
        Robot robot = new Robot(hardwareMap, start);
        if (robot.shooter == null || robot.drivebase == null) {
            idleShowingMissing("Tune 11 needs the drivetrain, odometry and flywheel switched on (ENABLED = true).");
            return;
        }

        // The shot source is shared by the whole app: put it back afterwards.
        ShotAiming.ShotSource savedSource = ShooterTunables.SHOT_SOURCE;
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.PHYSICS;
        try {
            Alliance alliance = Alliance.BLUE;
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.x) alliance = Alliance.BLUE;
                if (gamepad1.b) alliance = Alliance.RED;
                telemetry.addData("alliance (X = blue, B = red)", alliance);
                telemetry.addData("PLACE THE ROBOT AT (x, y, deg)", "%.1f, %.1f, %.0f",
                        start.getX(), start.getY(), Math.toDegrees(start.getHeading()));
                telemetry.addLine("Press PLAY. KEEP CLEAR OF THE WHEEL.");
                telemetry.update();
                sleep(20);
            }
            if (isStopRequested()) return;
            robot.setAlliance(alliance);

            Edge up = new Edge(), down = new Edge(), left = new Edge(), right = new Edge();
            while (opModeIsActive()) {
                robot.update();

                double turn = gamepad1.left_trigger > 0.5 && robot.canAim()
                        ? robot.aimAssistTurn() : Drivebase.logScale(gamepad1.right_stick_x);
                robot.drivebase.drive(Drivebase.logScale(-gamepad1.left_stick_y),
                        Drivebase.logScale(gamepad1.left_stick_x), turn);

                if (gamepad1.b) robot.shooter.setSpinning(false);
                else if (gamepad1.a) robot.shooter.setSpinning(true);

                if (!robot.feedIfReady(gamepad1.right_trigger > 0.5) && robot.intake != null) {
                    if (gamepad1.right_bumper) robot.intake.forward();
                    else if (gamepad1.left_bumper) robot.intake.backward();
                    else robot.intake.stop();
                }

                ShooterTunables.RPM_SCALE = TuningMath.adjust(ShooterTunables.RPM_SCALE,
                        up.rose(gamepad1.dpad_up), down.rose(gamepad1.dpad_down), 0.02, 0.5, 2.0);
                ShooterTunables.LATENCY_S = TuningMath.adjust(ShooterTunables.LATENCY_S,
                        right.rose(gamepad1.dpad_right), left.rose(gamepad1.dpad_left), 0.01, 0.0, 0.5);

                ShotAiming.Solution s = robot.shooter.getSolution();
                telemetry.addData("SET ShooterTunables.RPM_SCALE", "= %.2f", ShooterTunables.RPM_SCALE);
                telemetry.addData("SET ShooterTunables.LATENCY_S", "= %.2f", ShooterTunables.LATENCY_S);
                telemetry.addData("distance", "%.1f in", s.distanceIn);
                telemetry.addData("physics", s.ok ? String.format("wants %.0f rpm", s.rpm)
                        : "NO ANSWER (table speed, RPM_SCALE has no effect here): move farther, check the angle");
                telemetry.addData("flywheel (target / measured)", "%.0f / %.0f rpm",
                        robot.shooter.getFlywheel().getTargetRpm(), robot.shooter.getFlywheel().getRpm());
                robot.addTelemetry(telemetry);
                telemetry.update();
            }
        } finally {
            ShooterTunables.SHOT_SOURCE = savedSource;
            robot.stop(false);
        }
    }
}
