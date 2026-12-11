package commands.autonomous.routes;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathBuilder;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

import commands.autonomous.ChassisAim;
import commands.field.Alliance;
import commands.subsystems.grouped_subsystems.shooter.ShooterTunables;
import robot.HardwareCheck;
import robot.Robot;
import robot.RobotTunables;

/**
 * Runs one routine from {@link Routes}. Subclasses only name the alliance and the routine.
 * Abstract, so it does not appear on the Driver Station.
 *
 * One match clock covers everything: with RouteTunables.PARK_RESERVE_S left, the current step is dropped and the
 * robot drives to the loading zone. The end pose is saved so TeleOp starts where autonomous finished.
 *
 * Shooting: the shooter is fixed to the chassis, so at each SHOOT step the robot turns on the spot to the solved
 * aim heading ({@link ChassisAim}) while the flywheel spins up, then feeds.
 */
public abstract class RouteAuto extends LinearOpMode {

    protected abstract Alliance alliance();

    protected abstract Routes.Routine routine();

    private Robot robot;
    private final ElapsedTime match = new ElapsedTime();
    private String stage = "init";
    /** Set when a stop could not feed: the hive cannot have tipped, so the rest of the routine is dropped. */
    private boolean shotFailed;

    @Override
    public void runOpMode() {
        List<String> missing = HardwareCheck.missing(hardwareMap);
        if (!missing.isEmpty()) {
            while (!isStopRequested()) {
                telemetry.addLine("CONFIG ERROR: these devices are not in the robot configuration:");
                for (String m : missing) {
                    telemetry.addLine("  " + m);
                }
                telemetry.update();
                sleep(100);
            }
            return;
        }
        double[] start = Routes.pose(alliance(), RouteTunables.START);
        robot = new Robot(hardwareMap, new Pose(start[0], start[1], start[2]));
        try {
            if (robot.auto == null) {
                while (!isStopRequested()) {
                    telemetry.addLine("Autonomous needs the drivetrain and odometry switched on.");
                    telemetry.update();
                    sleep(100);
                }
                return;
            }
            robot.setAlliance(alliance());
            RobotTunables.FAR_CELL_UP = Routes.farCellUpAtStart(alliance());
            List<Routes.Step> steps = Routes.build(routine(), alliance());

            while (opModeInInit()) {
                telemetry.addData("routine", "%s %s", alliance(), routine());
                telemetry.addData("place the robot at (x, y, deg)", "%.1f, %.1f, %.0f",
                        start[0], start[1], Math.toDegrees(start[2]));
                if (routine() != Routes.Routine.PARK) {
                    telemetry.addData("shot source", ShooterTunables.SHOT_SOURCE);
                }
                telemetry.update();
            }
            if (isStopRequested()) {
                return;
            }
            match.reset();

            boolean previousShotSucceeded = false;
            for (Routes.Step step : steps) {
                if (!opModeIsActive()) {
                    break;
                }
                if (skip(step.kind, outOfTime(), shotFailed, previousShotSucceeded)) {
                    previousShotSucceeded = false;
                    continue;                       // skip ahead to PARK
                }
                stage = step.kind.name();
                switch (step.kind) {
                    case DRIVE:
                        drive(step.points, RouteTunables.DRIVE_POWER, true);
                        break;
                    case COLLECT:
                        collect(step.points);
                        break;
                    case SHOOT:
                        shotFailed = !shoot();
                        break;
                    case TIPPED:
                        robot.toggleFarCellUp();
                        break;
                    case PARK:
                        if (robot.shooter != null) {
                            robot.shooter.setSpinning(false);
                        }
                        stopIntake();
                        Pose now = robot.auto.getPose();
                        drive(Routes.parkPoints(alliance(), step, now.getX(), now.getY(), now.getHeading()),
                                RouteTunables.DRIVE_POWER, false);
                        break;
                }
                previousShotSucceeded = step.kind == Routes.Kind.SHOOT && !shotFailed;
            }
            stage = "done";
            while (opModeIsActive()) {
                tick();                             // hold the final pose
            }
        } finally {
            robot.stop();                           // saves the pose for TeleOp
        }
    }

    /**
     * Whether to pass over a step. PARK always runs. TIPPED only records the SHOOT just before it, so it runs if that
     * shot ran and succeeded, even when the clock ran out during it. Everything else stops once out of time or after a
     * failed shot.
     */
    static boolean skip(Routes.Kind kind, boolean outOfTime, boolean shotFailed, boolean previousShotSucceeded) {
        if (kind == Routes.Kind.PARK) {
            return false;
        }
        if (kind == Routes.Kind.TIPPED) {
            return !previousShotSucceeded;
        }
        return outOfTime || shotFailed;
    }

    private boolean outOfTime() {
        return match.seconds() > RouteTunables.AUTO_LENGTH_S - RouteTunables.PARK_RESERVE_S;
    }

    private void tick() {
        robot.update();
        telemetry.addData("step", stage);
        telemetry.addData("time", "%.1f s", match.seconds());
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    /** Drives straight lines from where the robot is through the points. */
    private void drive(List<double[]> points, double power, boolean stopForPark) {
        PathBuilder builder = robot.auto.pathBuilder();
        Pose from = robot.auto.getPose();
        int segments = 0;
        for (double[] p : points) {
            double turn = p[2] - from.getHeading();
            turn = Math.atan2(Math.sin(turn), Math.cos(turn));       // the short way round, never a full spin
            Pose to = new Pose(p[0], p[1], from.getHeading() + turn);
            if (Math.hypot(to.getX() - from.getX(), to.getY() - from.getY()) < 0.5) {
                continue;                           // already there
            }
            builder.addPath(new BezierLine(from, to)).setLinearHeadingInterpolation(from.getHeading(), to.getHeading());
            from = to;
            segments++;
        }
        if (segments == 0) {
            return;
        }
        robot.auto.getFollower().setMaxPower(power);
        robot.auto.followPath(builder.build(), true, RouteTunables.DRIVE_TIMEOUT_S * segments);
        while (opModeIsActive() && robot.auto.isBusyOrTimeout() && !(stopForPark && outOfTime())) {
            tick();
        }
        if (robot.auto.timedOut() || (stopForPark && outOfTime())) {
            robot.auto.cancelMove();
        }
    }

    /** Drives through the points with the intake and transfer running, then dwells a moment. */
    private void collect(List<double[]> points) {
        if (robot.intake != null) {
            robot.intake.forward();                 // the closed gate keeps balls out of the shooter
        }
        drive(points, RouteTunables.COLLECT_POWER, true);
        ElapsedTime dwell = new ElapsedTime();
        while (opModeIsActive() && !outOfTime() && dwell.seconds() < RouteTunables.COLLECT_DWELL_S) {
            tick();
        }
        stopIntake();
    }

    /**
     * Turns the chassis to the aim heading while the flywheel spins up, waits for the shot, then feeds for FEED_S
     * in total. False if it fed less than half of that.
     */
    private boolean shoot() {
        if (robot.shooter == null) {
            return false;
        }
        robot.shooter.setSpinning(true);
        ChassisAim aim = new ChassisAim(robot);
        ElapsedTime total = new ElapsedTime();
        ElapsedTime loop = new ElapsedTime();
        double fed = 0;
        boolean feeding = false;
        while (opModeIsActive() && !outOfTime() && fed < RouteTunables.FEED_S
                && total.seconds() < RouteTunables.SHOOT_TIMEOUT_S + fed) {
            if (feeding) {
                fed += loop.seconds();
            }
            loop.reset();
            tick();
            aim.update();                           // hold this spot, facing the shot
            feeding = robot.feedIfReady(true);
            if (!feeding) {
                stopIntake();
            }
        }
        stopIntake();
        return fed >= RouteTunables.FEED_S / 2;
    }

    private void stopIntake() {
        if (robot.intake != null) {
            robot.intake.stop();
        }
    }
}
