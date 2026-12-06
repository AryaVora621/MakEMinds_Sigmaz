package robot;

import commands.subsystems.drivebase.DrivetrainTunables;
import commands.subsystems.flower_mech.FlowerMechTunables;
import commands.subsystems.flywheel.FlywheelTunables;
import commands.subsystems.gate.GateTunables;
import commands.subsystems.intake.IntakeTunables;
import commands.subsystems.limelight.LimelightTunables;
import commands.subsystems.odom_pods.OdometryTunables;
import commands.subsystems.pollen_nectar.PollenNectarTunables;
import commands.subsystems.transfer.TransferTunables;
import commands.subsystems.turret.TurretTunables;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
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
 * Optional devices (the Axon analog feedback inputs) are not checked: a missing one just means no feedback.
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
            n.add(new Need("drive front left", DrivetrainTunables.FRONT_LEFT_NAME, DcMotorEx.class));
            n.add(new Need("drive front right", DrivetrainTunables.FRONT_RIGHT_NAME, DcMotorEx.class));
            n.add(new Need("drive back left", DrivetrainTunables.BACK_LEFT_NAME, DcMotorEx.class));
            n.add(new Need("drive back right", DrivetrainTunables.BACK_RIGHT_NAME, DcMotorEx.class));
        }
        if (on.odometry) {
            n.add(new Need("odometry (Pinpoint)", OdometryTunables.HARDWARE_NAME, GoBildaPinpointDriver.class));
        }
        if (on.intake) {
            n.add(new Need("intake motor", IntakeTunables.MOTOR_NAME, DcMotorEx.class));
        }
        if (on.transfer) {
            n.add(new Need("transfer motor", TransferTunables.MOTOR_NAME, DcMotorEx.class));
        }
        if (on.flywheel) {
            n.add(new Need("flywheel motor A", FlywheelTunables.MOTOR_NAME, DcMotorEx.class));
            n.add(new Need("flywheel motor B", FlywheelTunables.MOTOR_B_NAME, DcMotorEx.class));
        }
        if (on.turret) {
            n.add(new Need("turret servo A", TurretTunables.SERVO_A_NAME, Servo.class));
            n.add(new Need("turret servo B", TurretTunables.SERVO_B_NAME, Servo.class));
        }
        if (on.limelight) {
            n.add(new Need("limelight", LimelightTunables.HARDWARE_NAME, Limelight3A.class));
        }
        if (on.gate) {
            n.add(new Need("gate servo", GateTunables.SERVO_NAME, Servo.class));
        }
        if (on.flower) {
            n.add(new Need("flower mech servo A", FlowerMechTunables.SERVO_A_NAME, Servo.class));
            if (FlowerMechTunables.SERVO_COUNT >= 2) {
                n.add(new Need("flower mech servo B", FlowerMechTunables.SERVO_B_NAME, Servo.class));
            }
        }
        if (on.pollenNectar) {
            n.add(new Need("pollen/nectar servo A (rear)", PollenNectarTunables.SERVO_A_NAME, Servo.class));
            n.add(new Need("pollen/nectar servo B (forward)", PollenNectarTunables.SERVO_B_NAME, Servo.class));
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
