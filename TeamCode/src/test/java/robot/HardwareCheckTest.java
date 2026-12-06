package robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import commands.subsystems.drivebase.DrivetrainTunables;
import commands.subsystems.flower_mech.FlowerMechTunables;
import commands.subsystems.flywheel.FlywheelTunables;
import commands.subsystems.gate.GateTunables;
import commands.subsystems.intake.IntakeTunables;
import commands.subsystems.limelight.LimelightTunables;
import commands.subsystems.odom_pods.OdometryTunables;
import commands.subsystems.transfer.TransferTunables;
import commands.subsystems.turret.TurretTunables;

/** The ENABLED switches: what gets built ({@link Lineup}) and which devices are required. */
public class HardwareCheckTest {
    // order: drivetrain, odometry, intake, transfer, flywheel, turret, flower, gate, limelight
    private static final boolean[] DRIVE_ONLY = {true, true, false, false, false, false, false, false, false};
    private boolean[] saved;
    private int servoCount;

    @Before
    public void save() {
        saved = new boolean[]{DrivetrainTunables.ENABLED, OdometryTunables.ENABLED, IntakeTunables.ENABLED,
                TransferTunables.ENABLED, FlywheelTunables.ENABLED, TurretTunables.ENABLED,
                FlowerMechTunables.ENABLED, GateTunables.ENABLED, LimelightTunables.ENABLED};
        servoCount = FlowerMechTunables.SERVO_COUNT;
        FlowerMechTunables.SERVO_COUNT = 1;
    }

    @After
    public void restore() {
        set(saved);
        FlowerMechTunables.SERVO_COUNT = servoCount;
    }

    private static void set(boolean[] v) {
        DrivetrainTunables.ENABLED = v[0];
        OdometryTunables.ENABLED = v[1];
        IntakeTunables.ENABLED = v[2];
        TransferTunables.ENABLED = v[3];
        FlywheelTunables.ENABLED = v[4];
        TurretTunables.ENABLED = v[5];
        FlowerMechTunables.ENABLED = v[6];
        GateTunables.ENABLED = v[7];
        LimelightTunables.ENABLED = v[8];
    }

    private static void all(boolean on) {
        set(new boolean[]{on, on, on, on, on, on, on, on, on});
    }

    @Test
    public void driveOnlyRequiresFourDriveMotorsAndPinpoint() {
        set(DRIVE_ONLY);
        assertEquals("drivetrain, odometry", Lineup.fromSettings().summary());
        List<String> n = names();
        assertEquals(5, n.size());
        assertTrue(n.contains("pinPoint"));
    }

    @Test
    public void everythingOffRequiresNothingAndWarnsAboutNoSubsystem() {
        all(false);
        assertTrue(names().isEmpty());
        assertEquals("none", Lineup.fromSettings().summary());
        for (String w : Robot.placeholderWarnings()) {
            assertTrue(w, w.startsWith("TeleOp"));
        }
    }

    @Test
    public void eachSwitchAddsOnlyItsOwnDevices() {
        int[] extra = {1, 1, 2, 2, 1, 1, 1};   // intake, transfer, flywheel, turret, flower, gate, limelight
        for (int i = 0; i < extra.length; i++) {
            boolean[] v = DRIVE_ONLY.clone();
            v[2 + i] = true;
            set(v);
            assertEquals("switch " + i, 5 + extra[i], names().size());
        }
    }

    @Test
    public void everythingOnHasUniqueNames() {
        all(true);
        List<String> n = names();
        assertEquals(14, n.size());
        assertEquals("two devices share one config name: " + n, n.size(), new java.util.HashSet<>(n).size());
        assertFalse(HardwareCheck.checklist().isEmpty());
    }

    @Test
    public void shooterNeedsOdometryWhichNeedsDrivetrain() {
        all(true);
        DrivetrainTunables.ENABLED = false;
        Lineup l = Lineup.fromSettings();
        assertFalse(l.odometry);
        assertFalse(l.flywheel);
        assertFalse(l.turret);
        assertEquals(3, l.blocked.size());
        assertTrue(l.intake && l.transfer && l.flower && l.gate && l.limelight);
        assertFalse(names().contains(FlywheelTunables.MOTOR_NAME));
        assertFalse(names().contains(OdometryTunables.HARDWARE_NAME));
    }

    private static List<String> names() {
        List<String> n = new ArrayList<>();
        for (HardwareCheck.Need need : HardwareCheck.required()) n.add(need.name);
        return n;
    }
}
