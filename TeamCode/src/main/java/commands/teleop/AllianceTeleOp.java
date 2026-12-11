package commands.teleop;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.List;

import commands.autonomous.routes.Routes;
import commands.field.Alliance;
import commands.subsystems.drivebase.Drivebase;
import commands.subsystems.grouped_subsystems.shooter.ShooterTunables;
import robot.HardwareCheck;
import robot.Robot;
import robot.RobotTunables;

/**
 * What every match TeleOp shares: config check, building the robot, setting the alliance, the INIT loop and the
 * run loop. Subclasses only say which alliance they are and what the buttons do ({@link #controls}).
 * Abstract, so it does not appear on the Driver Station.
 *
 * Teleop starts from the pose the last autonomous saved (else TeleOpTunables.FALLBACK_* pose) and does not save
 * its own end pose. The saved pose is used once, unless the OpMode is stopped during INIT (then it is kept for
 * the next run). The target cell follows the robot's side of the field (RobotTunables.CELL_FROM_FIELD_SIDE); with
 * that off and no autonomous pose, it is reset to the alliance's start-of-match one.
 */
public abstract class AllianceTeleOp extends LinearOpMode {

    /** Which alliance this OpMode shoots for. */
    protected abstract Alliance alliance();

    /** Reads the gamepads and commands the robot. Called once per loop, right after robot.update(). */
    protected abstract void controls(Robot robot);

    /**
     * Drives from gamepad1's sticks. While aimAssist is true and there is a shot to aim at, the turn stick is
     * replaced by the aim assist, so the chassis turns to face the shot (the shooter is fixed to the chassis);
     * the driver keeps full control of forward and strafe.
     */
    protected void drive(Robot robot, boolean aimAssist) {
        if (robot.drivebase == null) {
            return;
        }
        double turn = aimAssist && robot.canAim()
                ? robot.aimAssistTurn()
                : Drivebase.logScale(gamepad1.right_stick_x);
        robot.drivebase.drive(
                Drivebase.logScale(-gamepad1.left_stick_y),
                Drivebase.logScale(gamepad1.left_stick_x),
                turn);
    }

    @Override
    public void runOpMode() {
        // Pre-flight: report every missing/misspelled robot-config device at once instead of crashing on the first.
        List<String> missing = HardwareCheck.missing(hardwareMap);
        if (!missing.isEmpty()) {
            while (!isStopRequested()) {
                telemetry.addLine("CONFIG ERROR: these devices are not in the robot configuration:");
                for (String m : missing) {
                    telemetry.addLine("  " + m);
                }
                telemetry.addLine("Fix the names in the config (or the constants), then re-run.");
                telemetry.addLine("To run without a subsystem, set ENABLED = false in its Tunables file.");
                telemetry.update();
                sleep(100);
            }
            return;
        }
        Robot robot = Robot.continuingFromAuto(hardwareMap,
                new Pose(TeleOpTunables.FALLBACK_X_IN, TeleOpTunables.FALLBACK_Y_IN, TeleOpTunables.FALLBACK_HEADING_RAD));

        // Always set it: the setting is static and would otherwise keep the previous OpMode's alliance.
        robot.setAlliance(alliance());
        if (robot.shooter != null) {
            robot.shooter.setRequireAim(ShooterTunables.TELEOP_REQUIRES_AIM);
        }
        // Autonomous keeps the raised cell up to date; without it the static value may be stale or for the other side.
        if (!robot.startedFromAuto() && !RobotTunables.CELL_FROM_FIELD_SIDE) {
            RobotTunables.FAR_CELL_UP = Routes.farCellUpAtStart(alliance());
        }

        try {
            while (opModeInInit()) {
                telemetry.addData("alliance", alliance());
                telemetry.addData("subsystems on", robot.lineup.summary());
                telemetry.addData("start pose", robot.startedFromAuto()
                        ? "from autonomous" : "FALLBACK (no autonomous pose saved)");
                telemetry.addData("target cell", Robot.raisedCellName());
                telemetry.addLine("Config check passed: all required devices found");
                telemetry.update();
            }
            if (isStopRequested()) {
                robot.returnCarriedPose();   // never drove: the next TeleOp still starts where autonomous ended
                return;
            }

            while (opModeIsActive()) {
                robot.update();
                controls(robot);
                robot.addTelemetry(telemetry);
                telemetry.update();
            }
        } finally {
            robot.stop(false);   // teleop does not overwrite the pose saved by autonomous
        }
    }
}
