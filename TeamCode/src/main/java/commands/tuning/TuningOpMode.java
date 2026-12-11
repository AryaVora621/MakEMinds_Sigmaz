package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.ArrayList;
import java.util.List;

import commands.field.Alliance;
import commands.field.FieldConstants;

/**
 * What every tuning OpMode shares. Abstract, so it does not appear on the Driver Station.
 *
 * Rules all tuning OpModes follow:
 *   - They are standalone: each looks up only its own devices and reports a missing one by name instead of
 *     crashing, so you can tune one subsystem with the rest of the robot unplugged or switched off.
 *   - Nothing moves until PLAY and a button press.
 *   - They never save anything: the screen shows the values to type into the Tunables file. Some can apply the
 *     values to the running app ("applied live") so the next tuning OpMode uses them without a redeploy; that
 *     lasts only until the Robot Controller app restarts.
 */
public abstract class TuningOpMode extends LinearOpMode {

    /** Rising-edge detector for one button. */
    public static final class Edge {
        private boolean was;

        /** True only on the loop the button goes from released to pressed. */
        public boolean rose(boolean now) {
            boolean r = now && !was;
            was = now;
            return r;
        }
    }

    private final List<String> missing = new ArrayList<>();

    /** Looks a motor up; a missing one is remembered for {@link #showMissing()} and null is returned. */
    protected DcMotorEx motor(String name, boolean reversed, boolean brake) {
        return motor(name, direction(reversed), brake);
    }

    protected DcMotorEx motor(String name, DcMotorSimple.Direction direction, boolean brake) {
        DcMotorEx m = null;
        try {
            m = hardwareMap.tryGet(DcMotorEx.class, name);
        } catch (RuntimeException ignored) {
            // treated as missing
        }
        if (m == null) {
            missing.add("motor \"" + name + "\"");
            return null;
        }
        m.setDirection(direction);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        return m;
    }

    /** Looks any device up without crashing; a missing one is remembered and null is returned. */
    protected <T> T device(Class<T> type, String name, String what) {
        T d = null;
        try {
            d = hardwareMap.tryGet(type, name);
        } catch (RuntimeException ignored) {
            // treated as missing
        }
        if (d == null) {
            missing.add(what + " \"" + name + "\"");
        }
        return d;
    }

    /** Remembers a problem (for example a subsystem that could not be built) to show with the missing devices. */
    protected void note(String problem) {
        missing.add(problem);
    }

    protected boolean anyMissing() {
        return !missing.isEmpty();
    }

    /** Adds one telemetry line per missing device. */
    protected void showMissing() {
        for (String m : missing) {
            telemetry.addData("MISSING", m + " (add it to the robot configuration, or fix the name in the Tunables file)");
        }
    }

    protected static DcMotorSimple.Direction direction(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    /** The first voltage sensor, or null. */
    protected VoltageSensor battery() {
        return hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
    }

    protected static double volts(VoltageSensor vs, double fallback) {
        if (vs == null) return fallback;
        double v = vs.getVoltage();
        return v > 1 ? v : fallback;
    }

    /** Shows the given lines (plus the missing devices) until PLAY. Returns false if STOP was pressed instead. */
    protected boolean waitForPlay(String... lines) {
        telemetry.setMsTransmissionInterval(50);
        while (!isStarted() && !isStopRequested()) {
            showMissing();
            for (String l : lines) {
                telemetry.addLine(l);
            }
            telemetry.addLine("Press PLAY. Nothing moves until you press a button.");
            telemetry.update();
            sleep(20);
        }
        return !isStopRequested();
    }

    protected static void setPower(DcMotor m, double power) {
        if (m != null) m.setPower(power);
    }

    /**
     * Checks that the four drive motors and the Pinpoint are in the robot configuration (the tuners that drive
     * around and need the robot pose build the Pedro follower, which crashes without them). Missing ones are
     * remembered for {@link #showMissing()}.
     */
    protected boolean driveAndOdometryPresent() {
        boolean ok = true;
        for (String n : new String[]{HardwareNames.FRONT_LEFT, HardwareNames.FRONT_RIGHT,
                HardwareNames.BACK_LEFT, HardwareNames.BACK_RIGHT}) {
            ok &= device(DcMotorEx.class, n, "drive motor") != null;
        }
        ok &= device(GoBildaPinpointDriver.class, HardwareNames.PINPOINT, "Pinpoint") != null;
        return ok;
    }

    /** Shows the missing devices until STOP. Use when the OpMode cannot run at all. */
    protected void idleShowingMissing(String why) {
        while (!isStopRequested()) {
            telemetry.addLine(why);
            showMissing();
            telemetry.update();
            sleep(100);
        }
    }

    /** Distance (inches) and bearing (radians, field frame) from a pose to the raised cell of the alliance's hive. */
    protected static double[] distanceAndBearing(double x, double y, Alliance alliance, boolean farCellUp) {
        double dx = FieldConstants.aimX(alliance) - x;
        double dy = FieldConstants.aimY(farCellUp) - y;
        return new double[]{Math.hypot(dx, dy), Math.atan2(dy, dx)};
    }
}
