package commands.subsystems.grouped_subsystems.shooter;

/**
 * Turns the chassis toward the shot (no hardware). The shooter is fixed to the chassis, so "aiming" means turning
 * the whole robot until its heading matches {@link ShotAiming.Solution#aimHeadingRad}.
 *
 * TeleOp uses {@link #turnCommand}: a proportional turn power that replaces the driver's turn stick while the
 * aim button is held. Autonomous does not use this; it asks the Pedro follower to hold the aim heading.
 * Gains live in ShooterTunables (AIM_*); tune them with the "Tune 09: Aim Assist" OpMode.
 */
public final class AimAssist {
    private AimAssist() {}

    /**
     * Turn power for Drivebase.drive (clockwise positive, -1..1) that reduces the aim error.
     *
     * @param aimErrorDeg aim heading minus robot heading, degrees, + = the robot must turn counter-clockwise
     * @param kP          turn power per degree of error
     * @param minPower    smallest power that still turns the robot (beats friction); used outside the deadband
     * @param maxPower    cap on the turn power
     * @param deadbandDeg inside this error the command is 0 (stops hunting around the target)
     * @return turn power; 0 for a NaN error or inside the deadband
     */
    public static double turnCommand(double aimErrorDeg, double kP, double minPower, double maxPower, double deadbandDeg) {
        if (Double.isNaN(aimErrorDeg) || Double.isInfinite(aimErrorDeg)) return 0;
        double abs = Math.abs(aimErrorDeg);
        if (abs <= Math.max(0, deadbandDeg)) return 0;
        double max = Math.max(0, Math.min(1, maxPower));
        double min = Math.max(0, Math.min(max, minPower));
        double mag = Math.max(min, Math.min(max, Math.abs(kP) * abs));
        // Positive error = turn counter-clockwise = NEGATIVE turn input (Drivebase turn is clockwise positive).
        return -Math.signum(aimErrorDeg) * mag;
    }

    /** Turn command with the gains from ShooterTunables. */
    public static double turnCommand(double aimErrorDeg) {
        return turnCommand(aimErrorDeg, ShooterTunables.AIM_KP, ShooterTunables.AIM_MIN_POWER,
                ShooterTunables.AIM_MAX_POWER, ShooterTunables.AIM_DEADBAND_DEG);
    }
}
