package commands.teleop;

import commands.subsystems.drivebase.Drivebase;
import robot.Robot;

/**
 * Two drivers. Shared code for both alliances: pick {@link RedTeleOp} or {@link BlueTeleOp} on the Driver Station.
 * Startup and the run loop are in {@link AllianceTeleOp}.
 *
 * BUTTON MAP
 *   INIT (before PLAY), gamepad1:
 *     BACK             send the turret to its centre (servo mid-travel); there is no encoder to re-zero
 *   RUN, gamepad1 (driver):
 *     left stick       drive / strafe
 *     right stick X    turn
 *     right bumper     intake + transfer forward
 *     left bumper      intake + transfer backward
 *   Notes: intake bumpers are ignored while gamepad2 right trigger is actually feeding.
 *   RUN, gamepad2 (operator):
 *     A                spin the flywheel up and keep aiming
 *     B                stop the flywheel
 *     right trigger    (held) feed a ball as soon as the shot is ready (flywheel and turret at target, robot
 *                      steady). The gate opens only while feeding; it is closed the rest of the time.
 *     Y                switch the carriage between pollen and nectar
 *     X                toggle the flower mechanism (rising edge; needs FlowerMechTunables.ENABLED);
 *                      when the flower mech is faulted, X clears the fault instead
 *     D-pad up/down    hive tipped: flip which cell is the aim target (RobotTunables.FAR_CELL_UP; rising edge)
 *
 * Subsystems are switched on/off in their Tunables files; the shooter aims continuously from the live pose, so it
 * works while driving. The turret aims; the chassis is never auto-turned.
 */
public abstract class TwoPlayerTeleOp extends AllianceTeleOp {
    private boolean xWasDown;
    private boolean dpadWasDown;
    private boolean yWasDown;

    @Override
    protected void controls(Robot robot) {
        if (gamepad2.x && !xWasDown) {
            robot.toggleFlower();
        }
        xWasDown = gamepad2.x;
        if (gamepad2.y && !yWasDown) {
            robot.togglePollenNectar();
        }
        yWasDown = gamepad2.y;
        boolean dpadDown = gamepad2.dpad_up || gamepad2.dpad_down;
        if (dpadDown && !dpadWasDown) {
            robot.toggleFarCellUp();   // hive tipped: gamepad2 D-pad up/down flips the aim cell
        }
        dpadWasDown = dpadDown;

        if (robot.shooter != null) {
            if (gamepad2.a) {
                robot.shooter.setSpinning(true);
            } else if (gamepad2.b) {
                robot.shooter.setSpinning(false);
            }
        }

        if (robot.drivebase != null) {
            robot.drivebase.drive(
                    Drivebase.logScale(-gamepad1.left_stick_y),
                    Drivebase.logScale(gamepad1.left_stick_x),
                    Drivebase.logScale(gamepad1.right_stick_x));
        }

        if (!robot.feedIfReady(gamepad2.right_trigger > TeleOpTunables.TRIGGER_PRESS_THRESHOLD)) {
            if (robot.intake != null) {
                if (gamepad1.right_bumper) {
                    robot.intake.forward();
                } else if (gamepad1.left_bumper) {
                    robot.intake.backward();
                } else {
                    robot.intake.stop();
                }
            }
        }
    }
}
