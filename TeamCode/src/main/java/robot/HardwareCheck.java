package robot;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;


/**
 * Pre-flight check: lists every robot-configuration device the enabled subsystems need, so a missing or
 * misspelled name is reported ALL AT ONCE (with the subsystem it belongs to) instead of crashing on the first
 * hardwareMap.get(). Call {@link #missing} before building the Robot and show the result in telemetry.
 *
 * Names come from the same constants the subsystems use, so this can never disagree with them.
 * Optional devices (the Axon analog feedback input) are not checked: a missing one just means no feedback.
 */
public final class HardwareCheck {
    private HardwareCheck() {}

    /** One required device: what it is for, its config name and its type. */
    public static final class Need {
        public final String purpose;
        public final String name;
        public final Class<?> type;

        Need(String purpose, String name, Class<?> type) {
            this.purpose = purpose;
            this.name = name;
            this.type = type;
        }
    }

    /** Every device the currently enabled subsystems require (hardware-free, unit tested). */
    public static List<Need> required() {
        Lineup on = Lineup.fromSettings();
        List<Need> n = new ArrayList<>();
        if (on.drivetrain) {
            n.add(new Need("drive front left", HardwareNames.FRONT_LEFT, DcMotorEx.class));
            n.add(new Need("drive front right", HardwareNames.FRONT_RIGHT, DcMotorEx.class));
            n.add(new Need("drive back left", HardwareNames.BACK_LEFT, DcMotorEx.class));
            n.add(new Need("drive back right", HardwareNames.BACK_RIGHT, DcMotorEx.class));
        }
        if (on.odometry) {
            n.add(new Need("odometry (Pinpoint)", HardwareNames.PINPOINT, GoBildaPinpointDriver.class));
        }
        if (on.intake) {
            n.add(new Need("intake motor", HardwareNames.INTAKE, DcMotorEx.class));
        }
        if (on.transfer) {
            n.add(new Need("transfer motor", HardwareNames.TRANSFER, DcMotorEx.class));
        }
        if (on.flywheel) {
            n.add(new Need("flywheel motor A", HardwareNames.FLYWHEEL, DcMotorEx.class));
            n.add(new Need("flywheel motor B", HardwareNames.FLYWHEEL_B, DcMotorEx.class));
        }
        if (on.gate) {
            n.add(new Need("gate servo", HardwareNames.GATE_SERVO, Servo.class));
        }
        return n;
    }

    /** One line per required device that is NOT in the robot configuration; empty = all present. */
    public static List<String> missing(HardwareMap hardwareMap) {
        List<String> out = new ArrayList<>();
        for (Need need : required()) {
            Object found = null;
            try {
                found = hardwareMap.tryGet(need.type, need.name);
            } catch (RuntimeException ignored) {
                // treated as missing
            }
            if (found == null) {
                out.add(need.purpose + ": \"" + need.name + "\" (" + need.type.getSimpleName() + ")");
            }
        }
        return out;
    }

    /** Every required config name, for printing a configuration checklist. */
    public static List<String> checklist() {
        List<String> out = new ArrayList<>();
        for (Need need : required()) {
            out.add(need.purpose + ": " + need.name + " (" + need.type.getSimpleName() + ")");
        }
        return out;
    }
}
