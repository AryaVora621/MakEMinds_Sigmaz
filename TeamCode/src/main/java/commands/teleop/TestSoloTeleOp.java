package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import commands.field.Alliance;
import commands.subsystems.gate.GateTunables;
import commands.subsystems.intake.IntakeTunables;
import commands.subsystems.transfer.TransferTunables;
import robot.Robot;

/**
 * One-driver TEST program (red alliance): everything by hand, with no auto-aim and no automatic feeding.
 *
 * BUTTON MAP (gamepad1 only)
 *     left stick         drive / strafe
 *     right stick X      turn
 *     right trigger      (held) run the flywheel only: the chassis does not turn and the gate does not open
 *     A                  (held) open the gate
 *     right bumper       press to switch the intake + transfer on or off (off at PLAY)
 *     left bumper        (held) intake + transfer backward (spit balls out)
 *     D-pad right/left   intake + transfer speed up / down by 0.05 (starts at 0.70)
 *     D-pad up/down      change a gate angle by 1 degree: the OPEN angle while A is held, otherwise the CLOSED angle
 *
 * The new gate angles last until the robot app restarts. To keep them, type them into {@link GateTunables}.
 * The speed is put back when the program stops, so match programs are not affected.
 */
@TeleOp(name = "Test Solo TeleOp", group = "Test")
public class TestSoloTeleOp extends AllianceTeleOp {
    private static final double START_INTAKE_POWER = 0.70;
    private static final double POWER_STEP = 0.05;
    private static final double GATE_STEP_DEG = 1;

    private double intakePower = START_INTAKE_POWER;
    private boolean intakeOn;
    private boolean toggleWasDown, upWasDown, downWasDown, leftWasDown, rightWasDown;

    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    public void runOpMode() {
        double savedIntakePower = IntakeTunables.POWER;
        double savedTransferPower = TransferTunables.POWER;
        try {
            super.runOpMode();
        } finally {
            IntakeTunables.POWER = savedIntakePower;
            TransferTunables.POWER = savedTransferPower;
        }
    }

    @Override
    protected void controls(Robot robot) {
        // Gate angles. Change them before the gate is commanded, so it moves this loop.
        double gateStep = 0;
        if (gamepad1.dpad_up && !upWasDown) {
            gateStep = GATE_STEP_DEG;
        } else if (gamepad1.dpad_down && !downWasDown) {
            gateStep = -GATE_STEP_DEG;
        }
        upWasDown = gamepad1.dpad_up;
        downWasDown = gamepad1.dpad_down;
        if (gamepad1.a) {
            GateTunables.OPEN_DEG = clamp(GateTunables.OPEN_DEG + gateStep, 0, 180);
            robot.forceGateOpen();   // otherwise the next robot.update() closes it
        } else {
            GateTunables.CLOSED_DEG = clamp(GateTunables.CLOSED_DEG + gateStep, 0, 180);
        }

        // Intake speed.
        if (gamepad1.dpad_right && !rightWasDown) {
            intakePower += POWER_STEP;
        } else if (gamepad1.dpad_left && !leftWasDown) {
            intakePower -= POWER_STEP;
        }
        rightWasDown = gamepad1.dpad_right;
        leftWasDown = gamepad1.dpad_left;
        // rounded so repeated steps stay on exact multiples of 0.05
        intakePower = clamp(Math.round(intakePower * 100) / 100.0, 0, 1);
        IntakeTunables.POWER = intakePower;
        TransferTunables.POWER = intakePower;

        if (gamepad1.right_bumper && !toggleWasDown) {
            intakeOn = !intakeOn;
        }
        toggleWasDown = gamepad1.right_bumper;

        drive(robot, false);   // no auto-aim
        if (robot.shooter != null) {
            robot.shooter.setSpinning(gamepad1.right_trigger > TeleOpTunables.TRIGGER_PRESS_THRESHOLD);
        }
        if (robot.intake != null) {
            if (gamepad1.left_bumper) {
                robot.intake.backward();
            } else if (intakeOn) {
                robot.intake.forward();
            } else {
                robot.intake.stop();
            }
        }

        telemetry.addData("intake", "%s at %.2f", intakeOn ? "ON" : "OFF", intakePower);
        telemetry.addData("gate OPEN / CLOSED deg", "%.0f / %.0f%s", GateTunables.OPEN_DEG,
                GateTunables.CLOSED_DEG, gamepad1.a ? "   (A held: D-pad up/down changes OPEN)" : "");
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
