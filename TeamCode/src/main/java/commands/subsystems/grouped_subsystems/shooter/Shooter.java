package commands.subsystems.grouped_subsystems.shooter;

import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.HardwareMap;

import commands.field.Alliance;
import commands.subsystems.flywheel.Flywheel;

/**
 * The flywheel plus the aiming math. The launch angle is fixed (there is no hood) and the shooter is fixed to the
 * chassis, so the robot aims by turning: face {@link #getAimHeadingRad()}.
 * Each loop: solve the shot with {@link ShotAiming} (ballistic physics, or {@link ShotTable} when
 * ShooterTunables.SHOT_SOURCE = TABLE), command the flywheel, report readiness.
 */
public class Shooter {

    private final Flywheel flywheel;

    private ShotAiming.Solution solution = new ShotAiming.Solution();
    private boolean spinning;
    /** False = feed without waiting for the chassis to face the shot (TeleOp sets this from ShooterTunables). */
    private boolean requireAim = true;
    /** RPM of the last solution that could fire (0 if none yet); held while the current one cannot. */
    private double lastFireRpm;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = new Flywheel(hardwareMap);
    }

    /** Spin the flywheel up to the solved RPM (true) or let it stop (false). */
    public void setSpinning(boolean on) {
        spinning = on;
    }

    public void setRequireAim(boolean require) {
        requireAim = require;
    }

    public boolean isSpinning() {
        return spinning;
    }

    /**
     * Call once per loop.
     *
     * @param pose      robot pose from the follower
     * @param velocity  robot field-frame velocity (in/s), for shooting while driving
     * @param omega     robot yaw rate (rad/s, CCW positive), for shooting while turning
     * @param farCellUp true if the far-side cell of our hive is the raised one
     */
    public void update(Pose pose, Vector velocity, double omega, Alliance alliance, boolean farCellUp) {
        solution = ShotAiming.solve(pose.getX(), pose.getY(), pose.getHeading(),
                velocity.getXComponent(), velocity.getYComponent(), omega, alliance, farCellUp);

        // Only a solution that can fire may change the RPM target; otherwise keep the last one.
        if (solution.canFire()) {
            lastFireRpm = Math.min(solution.rpm, Flywheel.maxRpm());
        }
        flywheel.setTargetRpm(spinning ? lastFireRpm : 0);
        flywheel.update();
    }

    /** True when the chassis faces the shot to within ShooterTunables.HEADING_TOLERANCE_DEG. */
    public boolean aimed() {
        return solution.canFire() && isAimed(solution.aimErrorDeg, ShooterTunables.HEADING_TOLERANCE_DEG);
    }

    /** Pure: true if the aim error is within the tolerance (a NaN error is never aimed). */
    public static boolean isAimed(double aimErrorDeg, double toleranceDeg) {
        return Math.abs(aimErrorDeg) <= toleranceDeg;
    }

    /** True when a ball may be fed: flywheel at speed, chassis aimed (if required), and {@link ShotAiming.Solution#canFire()}. */
    public boolean ready() {
        return spinning && flywheel.atTarget() && solution.canFire() && (!requireAim || aimed());
    }

    /** Field direction the shot must go (rad). The chassis must face this. */
    public double getAimHeadingRad() {
        return solution.aimHeadingRad;
    }

    /**
     * True if there is a direction to turn the chassis toward. This holds even where there is no shot (too close,
     * unmeasured geometry): the robot can still face the hive.
     */
    public boolean hasAim() {
        return solution.hasAim;
    }

    /** Aim heading minus robot heading (degrees, + = turn counter-clockwise); 0 while {@link #hasAim()} is false. */
    public double getAimErrorDeg() {
        return solution.hasAim ? solution.aimErrorDeg : 0;
    }

    public ShotAiming.Solution getSolution() {
        return solution;
    }

    public Flywheel getFlywheel() {
        return flywheel;
    }

    public void stop() {
        spinning = false;
        lastFireRpm = 0;
        flywheel.stop();
    }
}
