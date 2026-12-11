package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import commands.subsystems.drivebase.Drivebase;
import commands.subsystems.drivebase.DrivetrainTunables;

/**
 * TUNE 01: drive wheel names and directions. No Pedro, no other subsystem. Put the robot ON BLOCKS (wheels off the floor).
 *
 * gamepad 1:
 *   hold A / B / X / Y   run ONE wheel: A = front left, B = front right, X = back left, Y = back right
 *                        (at DrivetrainTunables.TEST_POWER)
 *   left stick           drive / strafe      right stick X   turn      (the normal TeleOp mix)
 *
 * What to check:
 *   1. Each button turns the wheel it names. If a different wheel turns, the config NAME is on the wrong port:
 *      fix the *_NAME in DrivetrainTunables (or the robot configuration).
 *   2. Each wheel turns so the robot would roll FORWARD. If one turns backward, flip its *_DIRECTION in
 *      DrivetrainTunables (Pedro's Constants reads the same values, so autonomous is fixed too).
 *   3. Stick forward = all four forward; stick right = strafe right (FL and BR forward, FR and BL backward);
 *      right stick right = turn clockwise (left wheels forward, right wheels backward).
 * The encoder counts are only for information (drive encoders need not be plugged in).
 */
@TeleOp(name = "Tune 01: Drive Wheel Directions", group = "Tuning")
public class DriveDirectionTuner extends TuningOpMode {
    @Override
    public void runOpMode() {
        String[] label = {"front left", "front right", "back left", "back right"};
        String[] name = {HardwareNames.FRONT_LEFT, HardwareNames.FRONT_RIGHT,
                HardwareNames.BACK_LEFT, HardwareNames.BACK_RIGHT};
        DcMotorEx[] m = {
                motor(name[0], DrivetrainTunables.FRONT_LEFT_DIRECTION, true),
                motor(name[1], DrivetrainTunables.FRONT_RIGHT_DIRECTION, true),
                motor(name[2], DrivetrainTunables.BACK_LEFT_DIRECTION, true),
                motor(name[3], DrivetrainTunables.BACK_RIGHT_DIRECTION, true)};
        Object[] dirs = {DrivetrainTunables.FRONT_LEFT_DIRECTION, DrivetrainTunables.FRONT_RIGHT_DIRECTION,
                DrivetrainTunables.BACK_LEFT_DIRECTION, DrivetrainTunables.BACK_RIGHT_DIRECTION};

        if (!waitForPlay("Tune 01: robot ON BLOCKS. Hold A=FL, B=FR, X=BL, Y=BR; sticks = normal drive.")) return;

        try {
            while (opModeIsActive()) {
                boolean[] hold = {gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y};
                double[] p;
                if (hold[0] || hold[1] || hold[2] || hold[3]) {
                    p = new double[4];
                    for (int i = 0; i < 4; i++) p[i] = hold[i] ? DrivetrainTunables.TEST_POWER : 0;
                } else {
                    p = Drivebase.mix(Drivebase.logScale(-gamepad1.left_stick_y),
                            Drivebase.logScale(gamepad1.left_stick_x), Drivebase.logScale(gamepad1.right_stick_x));
                }
                showMissing();
                for (int i = 0; i < 4; i++) {
                    setPower(m[i], p[i]);
                    telemetry.addData(label[i] + " (\"" + name[i] + "\", " + dirs[i] + ")",
                            m[i] == null ? "MISSING" : String.format("power %+.2f   encoder %d", p[i], m[i].getCurrentPosition()));
                }
                telemetry.addLine("Every wheel must roll the robot FORWARD on its button.");
                telemetry.addLine("Backward? flip that *_DIRECTION in DrivetrainTunables. Wrong wheel? fix its *_NAME.");
                telemetry.update();
            }
        } finally {
            for (DcMotorEx x : m) setPower(x, 0);
        }
    }
}
