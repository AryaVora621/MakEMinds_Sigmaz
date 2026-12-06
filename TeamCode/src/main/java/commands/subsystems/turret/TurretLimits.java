package commands.subsystems.turret;


/** The soft limits every turret controller uses: the two-Axon servo window in TurretTunables. */
public class TurretLimits {
    public static double min() {
        return TurretTunables.MIN_ANGLE_DEG;
    }

    public static double max() {
        return TurretTunables.MAX_ANGLE_DEG;
    }
}
