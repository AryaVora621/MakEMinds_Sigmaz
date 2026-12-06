package commands.subsystems.turret;

import commands.subsystems.turret.Turret.ZeroMode;

/**
 * Turret hardware, motion and soft-limit settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class TurretTunables {
    private TurretTunables() {}

    /** ON/OFF SWITCH. false = never initialized: no hardware is looked up and nothing runs. In TeleOp/auto it also needs drivetrain and odometry. */
    public static boolean ENABLED = true;

    // ================= Turret =================

    // ---- hardware ----
    /** Config name of turret servo A. */
    public static String SERVO_A_NAME = "turretServoA";          // PLACEHOLDER
    /** Config name of turret servo B. */
    public static String SERVO_B_NAME = "turretServoB";          // PLACEHOLDER
    /** Config name of servo A's analog feedback input (optional; missing from config = no feedback). */
    public static String FEEDBACK_A_NAME = "turretFeedbackA";    // PLACEHOLDER
    /** Config name of servo B's analog feedback input (optional; missing from config = no feedback). */
    public static String FEEDBACK_B_NAME = "turretFeedbackB";    // PLACEHOLDER

    // ---- directions ----
    /** Reverse servo A. Both servos turn the same way when the turret turns. Check on the robot. */
    public static boolean SERVO_A_REVERSED = false;              // PLACEHOLDER
    /** Reverse servo B. Normally NOT reversed (same pinion as A). Check on the robot. */
    public static boolean SERVO_B_REVERSED = false;              // PLACEHOLDER
    /** True if a positive (counter-clockwise) turret angle needs a LOWER servo angle. */
    public static boolean TURRET_REVERSED = false;               // PLACEHOLDER

    // ---- positions ----
    /** Servo angle (degrees, 0..AxonServo.TRAVEL_DEG) that points the turret straight ahead; default is mid-travel. */
    public static double CENTER_SERVO_DEG = 127.5;               // PLACEHOLDER: tune so 0 deg is straight ahead

    // ---- speed estimate / timing ----
    /**
     * Without trusted Axon feedback the reported angle is an estimate moving toward the target at this speed
     * (deg/s). atTarget() and the shooter's ready() wait for it. Set a bit BELOW the real loaded speed.
     * 0 = no estimate (angle jumps to the target at once).
     */
    public static double ASSUMED_SPEED_DEG_PER_S = 250;          // PLACEHOLDER: measure on the robot
    /** Cap on the loop time step (seconds) so the first update after init or a pause cannot jump the estimate. */
    public static double MAX_DT_S = 0.1;
    /** Turret counts as at target within this many degrees. */
    public static double AT_TARGET_TOLERANCE_DEG = 1.5;

    // ---- start angle (zero) ----
    /** Legacy switch: true = same as ZERO_MODE = PERSIST_FROM_LAST_OPMODE. */
    public static boolean USE_PERSISTED_ANGLE = false;
    /** How the starting angle is chosen: ZERO_AT_INIT (0 deg) or PERSIST_FROM_LAST_OPMODE (angle the last OpMode ended at). */
    public static ZeroMode ZERO_MODE = ZeroMode.ZERO_AT_INIT;
    /** A persisted angle older than this (seconds) is ignored (turret or robot may have been moved). */
    public static double PERSIST_MAX_AGE_S = 300;                // PLACEHOLDER: choose for your match flow

    // ================= TurretLimits =================

    // ---- limits ----
    /** Lowest allowed turret angle in degrees (the drive is 1:1, servo travel is about +-127.5). */
    public static double MIN_ANGLE_DEG = -125; // PLACEHOLDER: keep inside the real servo travel
    /** Highest allowed turret angle in degrees. */
    public static double MAX_ANGLE_DEG = 125;  // PLACEHOLDER
}
