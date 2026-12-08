package commands.teleop;

import android.graphics.Color;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import robot.RobotSettings;

/**
 * Wiring check for colorSensor, limitSwitch, pinPoint, turretServoA and turretServoB.
 * The turret rotation encoder is plugged into the "transfer" motor port; it is only read here, never reset.
 *
 * The turret is NOT ZEROED in this OpMode: nothing here reads an encoder or homes it.
 * The turret servos have a signal only while a dpad button is HELD. Letting go cuts it.
 * The command starts at 0.5 and moves slowly. A positional servo will first jump to the middle of its range;
 * a continuous-mode servo will start to spin. Keep the turret clear and let go if it strains or nears a stop.
 *
 * gamepad 1:
 *   dpad right / left (hold)   move the command up / down
 *   Y                          which servos: BOTH, A only, B only
 *   A                          mark the current turret encoder reading as 0 on screen
 */
@TeleOp(name = "Device Test", group = "Test")
public class DeviceTest extends LinearOpMode {
    private static final String COLOR = "colorSensor", LIMIT = "limitSwitch";
    private static final double RATE_PER_S = 0.05;

    private NormalizedColorSensor color;
    private DigitalChannel limitDigital;
    private TouchSensor limitTouch;
    private GoBildaPinpointDriver pinpoint;
    private DcMotor turretEncoder;
    private int turretMark;

    @Override
    public void runOpMode() {
        color = hardwareMap.tryGet(NormalizedColorSensor.class, COLOR);
        limitDigital = hardwareMap.tryGet(DigitalChannel.class, LIMIT);
        if (limitDigital != null) limitDigital.setMode(DigitalChannel.Mode.INPUT);
        else limitTouch = hardwareMap.tryGet(TouchSensor.class, LIMIT);
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, RobotSettings.Odometry.HARDWARE_NAME);

        turretEncoder = hardwareMap.tryGet(DcMotor.class, RobotSettings.Transfer.MOTOR_NAME);
        if (turretEncoder != null) turretEncoder.setDirection(DcMotorSimple.Direction.FORWARD);

        String nameA = RobotSettings.Turret.SERVO_A_NAME, nameB = RobotSettings.Turret.SERVO_B_NAME;
        Servo a = setUp(nameA), b = setUp(nameB);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("TURRET NOT ZEROED. Servos are off until a dpad button is held.");
            showDevices(nameA, a, nameB, b);
            telemetry.update();
        }

        String[] choices = {"BOTH", "A only", "B only"};
        int which = 0;
        double pos = 0.5;
        boolean lastY = false;
        ElapsedTime loop = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = Math.min(loop.seconds(), 0.1);
            loop.reset();
            if (gamepad1.y && !lastY) which = (which + 1) % choices.length;
            lastY = gamepad1.y;
            if (gamepad1.a && turretEncoder != null) turretMark = turretEncoder.getCurrentPosition();

            int way = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
            pos = Math.max(0, Math.min(1, pos + way * RATE_PER_S * dt));
            drive(a, way != 0 && which != 2, pos);
            drive(b, way != 0 && which != 1, pos);

            telemetry.addLine("TURRET NOT ZEROED. Hold dpad L/R to move, Y selects servos, A marks encoder.");
            telemetry.addData("selected", choices[which]);
            telemetry.addData("command", "%.3f (%s)", pos, way != 0 ? "SIGNAL ON" : "off");
            showDevices(nameA, a, nameB, b);
            telemetry.update();
        }
        drive(a, false, pos);
        drive(b, false, pos);
    }

    private Servo setUp(String name) {
        Servo s = hardwareMap.tryGet(Servo.class, name);
        if (s instanceof ServoImplEx) {
            ((ServoImplEx) s).setPwmRange(new PwmControl.PwmRange(
                    RobotSettings.AxonServo.PWM_MIN_US, RobotSettings.AxonServo.PWM_MAX_US));
        }
        return s;
    }

    private static void drive(Servo s, boolean on, double pos) {
        if (!(s instanceof ServoImplEx)) return;
        if (on) {
            ((ServoImplEx) s).setPwmEnable();
            s.setPosition(pos);
        } else {
            ((ServoImplEx) s).setPwmDisable();
        }
    }

    private String servoState(String name, Servo s) {
        if (s != null) return "ok (configured as Servo)";
        return hardwareMap.tryGet(CRServo.class, name) != null
                ? "configured as CRServo: this test will not move it" : "NOT FOUND";
    }

    private void showDevices(String nameA, Servo a, String nameB, Servo b) {
        if (turretEncoder == null) {
            telemetry.addData("turret encoder", "NOT FOUND: motor %s", RobotSettings.Transfer.MOTOR_NAME);
        } else {
            int raw = turretEncoder.getCurrentPosition();
            telemetry.addData("turret encoder", "raw %d, from mark %d ticks", raw, raw - turretMark);
        }
        telemetry.addData(nameA, servoState(nameA, a));
        telemetry.addData(nameB, servoState(nameB, b));

        if (color == null) {
            telemetry.addData(COLOR, "NOT FOUND");
        } else {
            NormalizedRGBA c = color.getNormalizedColors();
            float[] hsv = new float[3];
            Color.colorToHSV(c.toColor(), hsv);
            telemetry.addData(COLOR, "r %.3f g %.3f b %.3f, hue %.0f", c.red, c.green, c.blue, hsv[0]);
        }

        if (limitDigital != null) telemetry.addData(LIMIT, "digital state %s", limitDigital.getState());
        else if (limitTouch != null) telemetry.addData(LIMIT, "pressed %s", limitTouch.isPressed());
        else telemetry.addData(LIMIT, "NOT FOUND");

        if (pinpoint == null) {
            telemetry.addData(RobotSettings.Odometry.HARDWARE_NAME, "NOT FOUND");
        } else {
            pinpoint.update();
            telemetry.addData(RobotSettings.Odometry.HARDWARE_NAME, "%s, x enc %d, y enc %d",
                    pinpoint.getDeviceStatus(), pinpoint.getEncoderX(), pinpoint.getEncoderY());
        }
    }
}
