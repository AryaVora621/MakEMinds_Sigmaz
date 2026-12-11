package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import commands.subsystems.odom_pods.OdometryTunables;

/**
 * TUNE 08: Pinpoint odometry check, by hand. Moves nothing (no motor is touched): you push the robot. Only the
 * Pinpoint is needed. It opens the Pinpoint with the same OdometryTunables values Pedro uses, so a wrong pod
 * direction found here is the same wrong direction Pedro would see.
 *
 * It walks you through three pushes and judges each one:
 *   1. push straight FORWARD about 24 in      -> x must grow     (else flip PARALLEL_POD_DIRECTION)
 *   2. push straight LEFT about 24 in         -> y must grow     (else flip PERPENDICULAR_POD_DIRECTION)
 *   3. turn 90 degrees counter-clockwise ON THE SPOT -> heading must read about +90, and x / y should hardly move
 *      (x / y moving a lot during a pure turn means the pod offsets are wrong)
 *
 * gamepad 1:
 *   A   finished this push: judge it and go to the next       B   start again from push 1
 *   Y   recalibrate the IMU and zero (hold the robot STILL for about a second)
 *
 * Do this BEFORE the Pedro "Tuning" OpMode. For the pod offsets themselves use Pedro's Tuning > Localization >
 * Offsets Tuner, and for distance scale its Forward / Lateral Tuner.
 */
@TeleOp(name = "Tune 08: Pinpoint Odometry Check", group = "Tuning")
public class PinpointCheckTuner extends TuningOpMode {
    private static final double MIN_PUSH_IN = 6;
    private static final String[] ASK = {
            "1 of 3: push the robot straight FORWARD about 24 in, then press A",
            "2 of 3: push the robot straight to its LEFT about 24 in, then press A",
            "3 of 3: turn the robot 90 deg COUNTER-CLOCKWISE on the spot, then press A",
            "Done. B = start again."};

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pin = device(GoBildaPinpointDriver.class, HardwareNames.PINPOINT, "Pinpoint");
        if (pin != null) {
            // Same call order and argument meaning as Pedro's PinpointLocalizer: (parallel pod Y, perpendicular pod X).
            pin.setOffsets(OdometryTunables.PARALLEL_POD_OFFSET_IN, OdometryTunables.PERPENDICULAR_POD_OFFSET_IN, DistanceUnit.INCH);
            pin.setEncoderResolution(OdometryTunables.POD_TYPE);
            pin.setEncoderDirections(OdometryTunables.PARALLEL_POD_DIRECTION, OdometryTunables.PERPENDICULAR_POD_DIRECTION);
            pin.resetPosAndIMU();
        }

        if (!waitForPlay("Tune 08: no motor moves. Put the robot on the floor with room to push it 24 in.",
                "Keep it STILL while you press PLAY (the IMU calibrates).")) return;

        Edge a = new Edge(), b = new Edge(), y = new Edge();
        int step = 0;
        String[] result = {"", "", ""};

        while (opModeIsActive()) {
            if (pin == null) {
                showMissing();
                telemetry.addLine("Check the name in the robot configuration and HardwareNames.PINPOINT.");
                telemetry.update();
                sleep(50);
                continue;
            }
            pin.update();
            double x = pin.getPosX(DistanceUnit.INCH), yy = pin.getPosY(DistanceUnit.INCH);
            double h = pin.getHeading(AngleUnit.DEGREES);

            if (y.rose(gamepad1.y)) {
                pin.resetPosAndIMU();
            }
            if (b.rose(gamepad1.b)) {
                step = 0;
                result = new String[]{"", "", ""};
                zero(pin);
            }
            if (a.rose(gamepad1.a) && step < 3) {
                if (step == 0) {
                    result[0] = pushText(TuningMath.podVerdict(x, yy, MIN_PUSH_IN), x, yy, "x", "PARALLEL_POD_DIRECTION");
                } else if (step == 1) {
                    result[1] = pushText(TuningMath.podVerdict(yy, x, MIN_PUSH_IN), yy, x, "y", "PERPENDICULAR_POD_DIRECTION");
                } else {
                    result[2] = turnText(h, Math.hypot(x, yy));
                }
                step++;
                zero(pin);
            }

            GoBildaPinpointDriver.DeviceStatus st = pin.getDeviceStatus();
            telemetry.addData("STATUS", st == GoBildaPinpointDriver.DeviceStatus.READY ? "READY" : "PROBLEM: " + st);
            telemetry.addLine(">> " + ASK[step]);
            telemetry.addData("x forward / y left (in)", "%.2f / %.2f", x, yy);
            telemetry.addData("heading (deg, + = counter-clockwise)", "%.1f", h);
            telemetry.addData("raw pod ticks parallel / perpendicular", "%d / %d", pin.getEncoderX(), pin.getEncoderY());
            telemetry.addLine("---- results ----");
            telemetry.addData("forward push", result[0].isEmpty() ? "-" : result[0]);
            telemetry.addData("left push", result[1].isEmpty() ? "-" : result[1]);
            telemetry.addData("turn", result[2].isEmpty() ? "-" : result[2]);
            telemetry.addData("pod offsets in use (in)", "parallel %.2f, perpendicular %.2f%s",
                    OdometryTunables.PARALLEL_POD_OFFSET_IN, OdometryTunables.PERPENDICULAR_POD_OFFSET_IN,
                    OdometryTunables.PARALLEL_POD_OFFSET_IN == 0 && OdometryTunables.PERPENDICULAR_POD_OFFSET_IN == 0 ? "  (both 0 = unmeasured PLACEHOLDER)" : "");
            telemetry.addLine("A = judge this push | B = start again | Y = recalibrate IMU (hold still)");
            telemetry.update();
        }
    }

    /** Sets the pose to (0, 0, 0) without recalibrating the IMU, so the next push is measured from here. */
    private static void zero(GoBildaPinpointDriver pin) {
        pin.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0));
    }

    private static String pushText(TuningMath.PodVerdict v, double along, double across, String axis, String setting) {
        String moved = String.format("%s %+.1f in, other axis %+.1f in", axis, along, across);
        switch (v) {
            case OK:
                return "OK (" + moved + "). Compare " + String.format("%.1f", along) + " in with a tape measure.";
            case REVERSED:
                return "!! REVERSED (" + moved + "): flip OdometryTunables." + setting;
            case SWAPPED:
                return "!! WRONG AXIS (" + moved + "): the two pod cables are in each other's Pinpoint ports (swap X and Y)";
            default:
                return "too short to judge (" + moved + "): push at least " + MIN_PUSH_IN + " in. B to start again.";
        }
    }

    private static String turnText(double headingDeg, double driftIn) {
        String s;
        if (Math.abs(headingDeg) < 20) {
            s = String.format("too small to judge (%.0f deg)", headingDeg);
        } else if (headingDeg < 0) {
            s = String.format("!! heading went NEGATIVE (%.0f deg) for a counter-clockwise turn: the Pinpoint is mounted upside down or you turned clockwise", headingDeg);
        } else {
            s = String.format("OK, heading %+.0f deg (expect about +90)", headingDeg);
        }
        return s + String.format("; x/y drifted %.1f in during the turn%s", driftIn,
                driftIn > 2 ? " (large: the pod offsets are wrong, run Pedro's Offsets Tuner)" : " (fine)");
    }
}
