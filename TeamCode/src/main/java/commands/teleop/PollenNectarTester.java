package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import commands.subsystems.pollen_nectar.PollenNectarTunables;

/**
 * Finds how far each carriage servo should extend. Works whether or not the subsystem is ENABLED, and needs
 * nothing but the servos in the configuration. A servo is not commanded until you press the D-pad with it
 * selected, and that first press sends it to TESTER_START_POSITION.
 *
 * gamepad 1:
 *   X / B / Y          select servo A (rear) / servo B (forward) / both
 *   D-pad up / down    move +/- 0.01
 *   D-pad right / left move +/- 0.05
 *   left bumper        record the current positions as POLLEN mode
 *   right bumper       record the current positions as NECTAR mode
 */
@TeleOp(name = "Pollen Nectar Switch Tester", group = "Test")
public class PollenNectarTester extends LinearOpMode {
    @Override
    public void runOpMode() {
        String[] names = {PollenNectarTunables.SERVO_A_NAME, PollenNectarTunables.SERVO_B_NAME};
        boolean[] reversed = {PollenNectarTunables.SERVO_A_REVERSED, PollenNectarTunables.SERVO_B_REVERSED};
        String[] labels = {"A (rear)", "B (forward)"};
        Servo[] servos = new Servo[2];
        for (int i = 0; i < 2; i++) {
            servos[i] = hardwareMap.tryGet(Servo.class, names[i]);
            if (servos[i] != null) {
                servos[i].setDirection(reversed[i] ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            }
            telemetry.addData(labels[i] + " servo", servos[i] == null ? "MISSING: add servo \"" + names[i] + "\"" : "found");
        }
        telemetry.addLine("Press PLAY. Keep hands clear. Nothing moves until you press the D-pad.");
        telemetry.update();
        waitForStart();

        double[] position = {Double.NaN, Double.NaN};     // NaN = never commanded
        double[][] saved = new double[2][];               // [pollen mode, nectar mode]
        int selected = 0;                                 // 0 = A, 1 = B, 2 = both
        boolean upWas = false, downWas = false, leftWas = false, rightWas = false;

        while (opModeIsActive()) {
            if (gamepad1.x) selected = 0;
            if (gamepad1.b) selected = 1;
            if (gamepad1.y) selected = 2;

            double step = 0;
            if (gamepad1.dpad_up && !upWas) step = 0.01;
            if (gamepad1.dpad_down && !downWas) step = -0.01;
            if (gamepad1.dpad_right && !rightWas) step = 0.05;
            if (gamepad1.dpad_left && !leftWas) step = -0.05;
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;
            leftWas = gamepad1.dpad_left;
            rightWas = gamepad1.dpad_right;

            // BOTH with only one servo moved so far: first bring the other to the same position, so they are not
            // driven apart on a shared carriage.
            if (step != 0 && selected == 2 && Double.isNaN(position[0]) != Double.isNaN(position[1])) {
                int unmoved = Double.isNaN(position[0]) ? 0 : 1;
                if (servos[unmoved] != null) {
                    position[unmoved] = position[1 - unmoved];
                    servos[unmoved].setPosition(position[unmoved]);
                    step = 0;
                }
            }

            for (int i = 0; i < 2; i++) {
                if (step != 0 && servos[i] != null && (selected == i || selected == 2)) {
                    position[i] = Double.isNaN(position[i]) ? PollenNectarTunables.TESTER_START_POSITION
                            : Range.clip(position[i] + step, 0, 1);
                    servos[i].setPosition(position[i]);
                }
            }
            if (gamepad1.left_bumper) saved[0] = position.clone();
            if (gamepad1.right_bumper) saved[1] = position.clone();

            telemetry.addData("selected (X / B / Y)", selected == 2 ? "BOTH" : labels[selected]);
            for (int i = 0; i < 2; i++) {
                telemetry.addData(labels[i] + " servo", servos[i] == null ? "MISSING \"" + names[i] + "\""
                        : Double.isNaN(position[i]) ? "not moved yet" : String.format("%.2f", position[i]));
            }
            String[] mode = {"POLLEN_MODE", "NECTAR_MODE"};
            for (int m = 0; m < 2; m++) {
                if (saved[m] == null) {
                    telemetry.addData(mode[m], m == 0 ? "left bumper records" : "right bumper records");
                } else {
                    telemetry.addData(mode[m] + "_SERVO_A", "%.2f", saved[m][0]);
                    telemetry.addData(mode[m] + "_SERVO_B", "%.2f", saved[m][1]);
                }
            }
            telemetry.addLine("POLLEN ONLY: ignore the NECTAR lines. Left bumper records the start position.");
            if (saved[0] != null) {
                telemetry.addLine(String.format("PASTE: POLLEN_MODE_SERVO_A = %.2f;  POLLEN_MODE_SERVO_B = %.2f;", saved[0][0], saved[0][1]));
            }
            telemetry.addLine("Then in PollenNectarTunables set ENABLED = true (POLLEN_ONLY is already true).");
            telemetry.update();
        }
    }
}
