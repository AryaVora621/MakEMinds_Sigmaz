package commands.subsystems.pollen_nectar;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/** Holds the two carriage servos at the positions for pollen or for nectar. Starts on pollen. */
public class PollenNectarSwitch {
    private final Servo servoA;
    private final Servo servoB;
    private boolean nectar;

    public PollenNectarSwitch(HardwareMap hardwareMap) {
        servoA = hardwareMap.get(Servo.class, PollenNectarTunables.SERVO_A_NAME);
        servoB = hardwareMap.get(Servo.class, PollenNectarTunables.SERVO_B_NAME);
        servoA.setDirection(PollenNectarTunables.SERVO_A_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        servoB.setDirection(PollenNectarTunables.SERVO_B_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        select(false);
    }

    /** true = nectar positions, false = pollen positions. */
    public void select(boolean nectarSelected) {
        nectar = nectarSelected && !PollenNectarTunables.POLLEN_ONLY;
        servoA.setPosition(Range.clip(nectar ? PollenNectarTunables.NECTAR_MODE_SERVO_A
                : PollenNectarTunables.POLLEN_MODE_SERVO_A, 0, 1));
        servoB.setPosition(Range.clip(nectar ? PollenNectarTunables.NECTAR_MODE_SERVO_B
                : PollenNectarTunables.POLLEN_MODE_SERVO_B, 0, 1));
    }

    public void toggle() {
        select(!nectar);
    }

    public boolean isNectar() {
        return nectar;
    }
}
