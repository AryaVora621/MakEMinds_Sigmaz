package commands.autonomous;

import com.pedropathing.geometry.Pose;

import robot.Robot;

/**
 * Autonomous aiming: the shooter is fixed to the chassis, so the robot turns on the spot to face the shot.
 * Make one of these when the robot has stopped at a shooting spot, then call {@link #update()} once per loop
 * (after robot.update()). It asks the Pedro follower to hold the stop position at the shooter's aim heading, and
 * re-issues the hold only when the aim heading has moved by more than AutoAimTunables.AIM_REHOLD_DEG, so the
 * follower's heading controller is not restarted every loop.
 *
 * How well it settles depends on Pedro's heading PIDF: run the Pedro "Tuning" OpMode (Heading Tuner) first.
 */
public final class ChassisAim {
    private final Robot robot;
    /** Where the robot was when aiming started; the hold keeps this position so the robot does not creep. */
    private final Pose anchor;
    private double heldHeadingRad = Double.NaN;

    public ChassisAim(Robot robot) {
        this.robot = robot;
        this.anchor = robot != null && robot.auto != null ? robot.auto.getPose() : null;
    }

    /**
     * Call once per loop after robot.update(). Does nothing without odometry or a shooter. It turns toward the
     * target even where there is no shot solution (the shooter then simply never reports ready).
     */
    public void update() {
        if (anchor == null || robot.shooter == null || !robot.shooter.hasAim()) {
            return;
        }
        double aim = robot.shooter.getAimHeadingRad();
        if (needsRehold(heldHeadingRad, aim, AutoAimTunables.AIM_REHOLD_DEG)) {
            heldHeadingRad = aim;
            robot.auto.holdPoint(new Pose(anchor.getX(), anchor.getY(), aim));
        }
    }

    /** The heading currently being held (radians); NaN before the first hold. */
    public double heldHeadingRad() {
        return heldHeadingRad;
    }

    /**
     * Pure: true if a new hold must be issued: nothing is held yet, or the aim heading has moved more than
     * thresholdDeg from the held one (shortest way round). A NaN aim never triggers a hold.
     */
    static boolean needsRehold(double heldRad, double aimRad, double thresholdDeg) {
        if (Double.isNaN(aimRad) || Double.isInfinite(aimRad)) {
            return false;
        }
        if (Double.isNaN(heldRad)) {
            return true;
        }
        double d = aimRad - heldRad;
        d = Math.atan2(Math.sin(d), Math.cos(d));
        return Math.abs(Math.toDegrees(d)) > thresholdDeg;
    }
}
