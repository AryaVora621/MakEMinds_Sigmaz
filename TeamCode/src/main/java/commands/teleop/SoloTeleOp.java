package commands.teleop;

import robot.Robot;

/**
 * One driver. Pick {@link RedSoloTeleOp} or {@link BlueSoloTeleOp} on the Driver Station.
 * Startup and the run loop are in {@link AllianceTeleOp}.
 *
 * Intake and transfer run forward the whole time after PLAY. The closed gate keeps balls out of the shooter.
 *
 * BUTTON MAP (gamepad1 only)
 *     left stick       drive / strafe
 *     right stick X    turn
 *     right trigger    (held) SHOOT: spins the flywheel and turns the chassis to face the shot by itself (the turn
 *                      stick is ignored while held; drive and strafe still work). The gate opens once the shot is
 *                      ready (flywheel up to speed, robot steady). Release to stop the flywheel and
 *                      close the gate.
 *     left bumper      (held) intake + transfer backward (spit balls out)
 *     A or right bumper (held) open the gate, ready or not
 *     D-pad up/down    only with RobotTunables.CELL_FROM_FIELD_SIDE off: hive tipped, flip the target cell
 */
public abstract class SoloTeleOp extends AllianceTeleOp {
    private boolean dpadWasDown;

    @Override
    protected void controls(Robot robot) {
        if (gamepad1.a || gamepad1.right_bumper) {
            robot.forceGateOpen();
        }

        boolean dpadDown = gamepad1.dpad_up || gamepad1.dpad_down;
        if (dpadDown && !dpadWasDown) {
            robot.toggleFarCellUp();
        }
        dpadWasDown = dpadDown;

        boolean shoot = gamepad1.right_trigger > TeleOpTunables.TRIGGER_PRESS_THRESHOLD;
        drive(robot, shoot);

        if (robot.shooter != null) {
            robot.shooter.setSpinning(shoot);
        }
        // feedIfReady opens the gate only when the shot is ready; otherwise it keeps the gate closed.
        if (!robot.feedIfReady(shoot) && robot.intake != null) {
            if (gamepad1.left_bumper) {
                robot.intake.backward();
            } else {
                robot.intake.forward();
            }
        }
    }
}
