package commands.teleop;

import commands.subsystems.drivebase.Drivebase;
import robot.Robot;

/**
 * One driver. Pick {@link RedSoloTeleOp} or {@link BlueSoloTeleOp} on the Driver Station.
 * Startup and the run loop are in {@link AllianceTeleOp}.
 *
 * Intake and transfer run forward the whole time after PLAY. The closed gate keeps balls out of the shooter.
 *
 * BUTTON MAP (gamepad1 only)
 *     BACK             (before PLAY) send the turret to its centre
 *     left stick       drive / strafe
 *     right stick X    turn
 *     right trigger    (held) spin the shooter; the gate opens once the shot is ready (flywheel up to speed,
 *                      aimed, robot steady). Release to stop the flywheel and close the gate.
 *     Y                switch the carriage between pollen and nectar
 *     X                toggle the flower mechanism (clears a fault first)
 *     D-pad up/down    hive tipped: flip which cell is the aim target
 */
public abstract class SoloTeleOp extends AllianceTeleOp {
    private boolean xWasDown;
    private boolean dpadWasDown;
    private boolean yWasDown;

    @Override
    protected void controls(Robot robot) {
        if (gamepad1.x && !xWasDown) {
            robot.toggleFlower();
        }
        xWasDown = gamepad1.x;
        if (gamepad1.y && !yWasDown) {
            robot.togglePollenNectar();
        }
        yWasDown = gamepad1.y;
        boolean dpadDown = gamepad1.dpad_up || gamepad1.dpad_down;
        if (dpadDown && !dpadWasDown) {
            robot.toggleFarCellUp();
        }
        dpadWasDown = dpadDown;

        if (robot.drivebase != null) {
            robot.drivebase.drive(
                    Drivebase.logScale(-gamepad1.left_stick_y),
                    Drivebase.logScale(gamepad1.left_stick_x),
                    Drivebase.logScale(gamepad1.right_stick_x));
        }

        boolean shoot = gamepad1.right_trigger > TeleOpTunables.TRIGGER_PRESS_THRESHOLD;
        if (robot.shooter != null) {
            robot.shooter.setSpinning(shoot);
        }
        // feedIfReady opens the gate only when the shot is ready; otherwise it keeps the gate closed.
        if (!robot.feedIfReady(shoot) && robot.intake != null) {
            robot.intake.forward();
        }
    }
}
