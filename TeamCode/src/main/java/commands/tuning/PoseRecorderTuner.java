package commands.tuning;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.ArrayList;
import java.util.List;

import commands.autonomous.AutoDrivebase;
import commands.autonomous.routes.RouteTunables;
import commands.autonomous.routes.Routes;
import commands.field.Alliance;
import commands.subsystems.drivebase.Drivebase;

/**
 * TUNE 12: record field positions for RouteTunables and TeleOpTunables.FALLBACK_*. Drive (or push) the robot to a
 * spot, press A, and copy the numbers. Needs the drive motors and the Pinpoint, with Pedro localization tuned.
 *
 * INIT, gamepad 1:   X = BLUE alliance, B = RED alliance.
 *   Place the robot at the autonomous start (RouteTunables.START, mirrored for blue) before PLAY.
 *
 * RUN, gamepad 1:
 *   left stick / right stick X    drive, strafe / turn
 *   A                             record this spot          X   delete the last one
 *
 * Positions are always shown the way RouteTunables wants them: written for RED, whichever alliance you drive on.
 * TeleOpTunables.FALLBACK_* is the real position on the field and heading in radians: the "teleop" line.
 */
@TeleOp(name = "Tune 12: Pose Recorder", group = "Tuning")
public class PoseRecorderTuner extends TuningOpMode {
    @Override
    public void runOpMode() {
        if (!driveAndOdometryPresent()) {
            idleShowingMissing("Tune 12 needs the drive motors and the Pinpoint:");
            return;
        }

        Alliance alliance = Alliance.BLUE;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            double[] s = Routes.pose(alliance, RouteTunables.START);
            telemetry.addData("alliance (X = blue, B = red)", alliance);
            telemetry.addData("PLACE THE ROBOT AT (x, y, deg)", "%.1f, %.1f, %.0f", s[0], s[1], Math.toDegrees(s[2]));
            telemetry.addLine("Press PLAY.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        double[] s = Routes.pose(alliance, RouteTunables.START);
        AutoDrivebase auto = new AutoDrivebase(hardwareMap, new Pose(s[0], s[1], s[2]));
        Drivebase drive = new Drivebase(hardwareMap);      // after the follower so its motor setup wins
        Edge a = new Edge(), x = new Edge();
        List<String> recorded = new ArrayList<>();

        try {
            while (opModeIsActive()) {
                auto.update();
                drive.drive(Drivebase.logScale(-gamepad1.left_stick_y), Drivebase.logScale(gamepad1.left_stick_x),
                        Drivebase.logScale(gamepad1.right_stick_x));

                Pose p = auto.getPose();
                // Routes.pose turns red into this alliance by a half turn, so applying it again turns it back.
                double[] red = Routes.pose(alliance, new double[]{p.getX(), p.getY(), Math.toDegrees(p.getHeading())});
                String route = String.format("{%.1f, %.1f, %.0f}", red[0], red[1], Math.toDegrees(red[2]));
                String teleop = String.format("X %.1f  Y %.1f  HEADING_RAD %.3f", p.getX(), p.getY(), p.getHeading());

                if (a.rose(gamepad1.a)) recorded.add(route + "   teleop: " + teleop);
                if (x.rose(gamepad1.x) && !recorded.isEmpty()) recorded.remove(recorded.size() - 1);

                telemetry.addData("RouteTunables (red)", route);
                telemetry.addData("teleop", teleop);
                telemetry.addLine("---- recorded (A = add, X = delete last) ----");
                for (int i = 0; i < recorded.size(); i++) {
                    telemetry.addLine((i + 1) + ": " + recorded.get(i));
                }
                telemetry.update();
            }
        } finally {
            try { auto.getFollower().breakFollowing(); } catch (RuntimeException ignored) { }
            try { drive.stop(); } catch (RuntimeException ignored) { }
        }
    }
}
