package robot;

import java.util.ArrayList;
import java.util.List;

import commands.subsystems.drivebase.DrivetrainTunables;
import commands.subsystems.flywheel.FlywheelTunables;
import commands.subsystems.gate.GateTunables;
import commands.subsystems.intake.IntakeTunables;
import commands.subsystems.odom_pods.OdometryTunables;
import commands.subsystems.transfer.TransferTunables;

/**
 * Which subsystems get built, worked out from the ENABLED switch in each subsystem's Tunables file.
 * {@link Robot} and {@link HardwareCheck} both use this, so they can never disagree. No hardware here.
 *
 * Dependencies: odometry needs the drivetrain (the Pedro follower owns the drive motors), and the flywheel
 * needs odometry (the shot is aimed from the robot pose). A subsystem switched on without what it needs is left
 * off and listed in {@link #blocked}.
 */
public final class Lineup {
    public final boolean drivetrain, odometry, intake, transfer, flywheel, gate;
    /** One line per subsystem that is switched on but cannot run. */
    public final List<String> blocked = new ArrayList<>();

    private Lineup() {
        drivetrain = DrivetrainTunables.ENABLED;
        odometry = needs("odometry", OdometryTunables.ENABLED, drivetrain, "drivetrain");
        flywheel = needs("flywheel", FlywheelTunables.ENABLED, odometry, "odometry");
        intake = IntakeTunables.ENABLED;
        transfer = TransferTunables.ENABLED;
        gate = GateTunables.ENABLED;
    }

    private boolean needs(String name, boolean wanted, boolean available, String dependency) {
        if (wanted && !available) {
            blocked.add(name + " is on but needs " + dependency);
        }
        return wanted && available;
    }

    /** The lineup for the current switch values. */
    public static Lineup fromSettings() {
        return new Lineup();
    }

    /** Names of the subsystems that will be built, for telemetry. */
    public String summary() {
        String[] names = {"drivetrain", "odometry", "intake", "transfer", "flywheel", "gate"};
        boolean[] on = {drivetrain, odometry, intake, transfer, flywheel, gate};
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < names.length; i++) {
            if (on[i]) s.append(s.length() == 0 ? "" : ", ").append(names[i]);
        }
        return s.length() == 0 ? "none" : s.toString();
    }
}
