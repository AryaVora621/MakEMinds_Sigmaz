package commands.teleop.demo;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import commands.subsystems.drivebase.Drivebase;

/**
 * Normal mecanum driving with a HuskyLens ball assist. Teach the ball color on the HuskyLens first (Color Recognition,
 * learn button, shows ID1).
 *   gamepad1 left stick = drive / strafe, right stick X = turn (same feel as Two Player TeleOp)
 *   hold RIGHT TRIGGER = aim assist: the robot turns to face the ball while you keep driving with the left stick
 *   hold LEFT TRIGGER  = auto approach: drives to the ball and stops at the hold distance (sticks still add on top)
 *   A (while the ball is seen) = make the current distance the hold distance
 *   right bumper held = slow mode (40 %)
 * With no ball in view the assist does nothing and you drive normally. STOP always ends it.
 */
// Off for competition (owner 11/28). Delete the @Disabled line to bring it back.
@Disabled
@TeleOp(name = "Demo: Ball Assist Drive", group = "Demo")
public class BallAssistDrive extends LinearOpMode {
    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        HuskyLens husky = hardwareMap.tryGet(HuskyLens.class, "huskylens");
        Drivebase drive = new Drivebase(hardwareMap);
        boolean alive = husky != null && husky.knock();
        if (alive) husky.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("HuskyLens", husky == null ? "NOT FOUND (driving works, no assist)"
                    : alive ? "found, color mode" : "not answering (driving works, no assist)");
            telemetry.addLine("RT = aim at ball, LT = drive to ball, A = hold this distance, RB = slow");
            telemetry.update();
        }
        if (isStopRequested()) return;

        double targetW = 70;
        ElapsedTime seen = new ElapsedTime();
        try {
            while (opModeIsActive()) {
                double f = Drivebase.logScale(-gamepad1.left_stick_y);
                double s = Drivebase.logScale(gamepad1.left_stick_x);
                double t = Drivebase.logScale(gamepad1.right_stick_x);

                HuskyLens.Block ball = null;
                if (alive) {
                    for (HuskyLens.Block b : husky.blocks()) {
                        if (b.id >= 1 && (ball == null || b.width * b.height > ball.width * ball.height)) ball = b;
                    }
                }
                if (ball != null) seen.reset();
                if (ball != null && gamepad1.a) targetW = Math.max(20, ball.width);

                String assist = "off";
                if (ball != null && (gamepad1.right_trigger > 0.3 || gamepad1.left_trigger > 0.3)) {
                    double[] c = HuskyFollowMath.command(ball.x, ball.width, targetW);
                    t = c[1];                                   // assist owns turning while a trigger is held
                    assist = "aim";
                    if (gamepad1.left_trigger > 0.3) {
                        f = Math.max(-1, Math.min(1, f + c[0]));
                        assist = "approach";
                    }
                }

                double scale = gamepad1.right_bumper ? 0.4 : 1.0;
                drive.drive(f * scale, s * scale, t * scale);

                telemetry.addData("ball", ball == null ? (seen.seconds() < 0.5 ? "flicker" : "not seen")
                        : "x " + ball.x + "  width " + ball.width + " (hold " + (int) targetW + ")");
                telemetry.addData("assist", assist);
                telemetry.addData("fwd / strafe / turn", "%.2f / %.2f / %.2f", f * scale, s * scale, t * scale);
                telemetry.update();
            }
        } finally {
            drive.stop();
        }
    }
}
