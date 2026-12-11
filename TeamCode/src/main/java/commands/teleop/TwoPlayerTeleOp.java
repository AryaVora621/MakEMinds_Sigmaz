package commands.teleop;

import robot.Robot;

/**
 * Two drivers. Shared code for both alliances: pick {@link RedTeleOp} or {@link BlueTeleOp} on the Driver Station.
 * Startup and the run loop are in {@link AllianceTeleOp}.
 *
 * BUTTON MAP
 *   RUN, gamepad1 (driver):
 *     left stick       drive / strafe
 *     right stick X    turn
 *     left trigger     (held) AIM: the chassis turns to face the shot by itself (the turn stick is ignored while
 *                      held; drive and strafe still work). The shooter is fixed to the chassis, so the robot must
 *                      face the hive cell before it can fire.
 *     right bumper     intake + transfer forward
 *     left bumper      intake + transfer backward
 *   Notes: intake bumpers are ignored while gamepad2 right trigger is actually feeding.
 *   RUN, gamepad2 (operator):
 *     A                spin the flywheel up (it keeps tracking the distance)
 *     B                stop the flywheel
 *     right bumper     (held) open the gate, ready or not (does not run the intake)
 *     right trigger    (held) feed a ball as soon as the shot is ready (flywheel at speed, robot
 *                      steady). The gate opens only while feeding; it is closed the rest of the time.
 *     D-pad up/down    only with RobotTunables.CELL_FROM_FIELD_SIDE off: hive tipped, flip the target cell
 *
 * Subsystems are switched on/off in their Tunables files; the shot is solved continuously from the live pose.
 * Telemetry shows the aim error in degrees, so the driver can also line up by hand.
 */
public abstract class TwoPlayerTeleOp extends AllianceTeleOp {
    private boolean dpadWasDown;

    @Override
    protected void controls(Robot robot) {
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

        drive(robot, gamepad1.left_trigger > TeleOpTunables.TRIGGER_PRESS_THRESHOLD);

        if (gamepad2.right_bumper) {
            robot.forceGateOpen();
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
