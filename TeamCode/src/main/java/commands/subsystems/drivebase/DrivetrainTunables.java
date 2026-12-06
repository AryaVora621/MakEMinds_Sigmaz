package commands.subsystems.drivebase;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Mecanum drivetrain settings.
 * Edit values here, then rebuild and redeploy. "PLACEHOLDER" = a guess still to be measured on the robot.
 * Fields are not final on purpose: some change while running and unit tests change some.
 */
public final class DrivetrainTunables {
    private DrivetrainTunables() {}

    /** ON/OFF SWITCH. false = no drive motors are used (this also turns off odometry, flywheel and turret). */
    public static boolean ENABLED = true;


    // ---- hardware names ----
    /** Config name of the front-left drive motor. */
    public static String FRONT_LEFT_NAME = "frontLeft";
    /** Config name of the front-right drive motor. */
    public static String FRONT_RIGHT_NAME = "frontRight";
    /** Config name of the back-left drive motor. */
    public static String BACK_LEFT_NAME = "backLeft";
    /** Config name of the back-right drive motor. */
    public static String BACK_RIGHT_NAME = "backRight";

    // ---- directions (flip one if that wheel spins backwards; check with the Drivetrain Test OpMode) ----
    /** Front-left motor direction. */
    public static DcMotorSimple.Direction FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** Front-right motor direction. */
    public static DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    /** Back-left motor direction. */
    public static DcMotorSimple.Direction BACK_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** Back-right motor direction. */
    public static DcMotorSimple.Direction BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // ---- behaviour ----
    /** What the wheels do at zero power: BRAKE holds position, FLOAT coasts. Set by Drivebase at init; note Pedro's follower switches the drive motors to FLOAT whenever it starts or breaks a path (followPath, holdPoint, Robot.stop). */
    public static DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

    // ---- driver input ----
    /** Log stick curve strength (must be > 0, unitless). Higher = MORE sensitive near the centre (0.1 stick gives about 0.28 power at 9). */
    public static double LOG_STRENGTH = 9;

    // ---- Drivetrain Test OpMode ----
    /** Power (0..1) applied to a single wheel while A/B/X/Y is held in the Drivetrain Test OpMode. */
    public static double TEST_POWER = 0.3;
}
