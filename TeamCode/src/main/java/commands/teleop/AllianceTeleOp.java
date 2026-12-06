package commands.teleop;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.List;

import commands.field.Alliance;
import robot.HardwareCheck;
import robot.Robot;

/**
 * What every match TeleOp shares: config check, building the robot, setting the alliance, the INIT loop and the
 * run loop. Subclasses only say which alliance they are and what the buttons do ({@link #controls}).
 * Abstract, so it does not appear on the Driver Station.
 *
 * INIT (before PLAY), gamepad1: BACK sends the turret to its centre (servo mid-travel).
 * Teleop starts from the pose the last autonomous saved (else TeleOpTunables.FALLBACK_* pose) and does not save
 * its own end pose.
 */
public abstract class AllianceTeleOp extends LinearOpMode {

    /** Which alliance this OpMode shoots for. */
    protected abstract Alliance alliance();

    /** Reads the gamepads and commands the robot. Called once per loop, right after robot.update(). */
    protected abstract void controls(Robot robot);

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
                telemetry.update();
                sleep(100);
            }
            return;
        }
        Robot robot = Robot.continuingFromAuto(hardwareMap,
                new Pose(TeleOpTunables.FALLBACK_X_IN, TeleOpTunables.FALLBACK_Y_IN, TeleOpTunables.FALLBACK_HEADING_RAD));

        // Always set it: the setting is static and would otherwise keep the previous OpMode's alliance.
        robot.setAlliance(alliance());

        try {
            boolean backWasDown = false;
            while (opModeInInit()) {
                if (gamepad1.back && !backWasDown) {
                    robot.rezeroTurret();
                }
                backWasDown = gamepad1.back;

                telemetry.addData("alliance", alliance());
                telemetry.addData("turret (BACK = send to centre)", robot.turretZeroSource());
                telemetry.addLine("Config check passed: all required devices found");
                telemetry.update();
            }
            if (isStopRequested()) {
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
