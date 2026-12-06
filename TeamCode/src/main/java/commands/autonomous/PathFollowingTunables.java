package commands.autonomous;

/**
 * Pedro path constraints (follower gains stay in pedroPathing.Constants).
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class PathFollowingTunables {
    private PathFollowingTunables() {}


    // ---- Pedro PathConstraints ----
    /** Path completion t-value (0..1) at which Pedro considers a path finished. */
    public static double TVALUE_CONSTRAINT = 0.99;
    /** Milliseconds Pedro keeps correcting after a path is parametrically finished (Pedro's timeoutConstraint). */
    public static double TIMEOUT_CONSTRAINT_MS = 100;
    /** Braking strength multiplier (unitless, 1 = default). */
    public static double BRAKING_STRENGTH = 1;
    /** Braking start multiplier (unitless, 1 = default). */
    public static double BRAKING_START = 1;

    // ---- AutoDrivebase ----
    /** Longest loop time (seconds) the motion profile will believe; guards against a one-off hiccup. */
    public static double MAX_DT_S = 0.1;
}
