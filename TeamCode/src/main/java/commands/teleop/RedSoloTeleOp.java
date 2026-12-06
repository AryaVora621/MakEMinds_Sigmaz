package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import commands.field.Alliance;

/** One-driver match program for the RED alliance. Buttons and behaviour are in {@link SoloTeleOp}. */
@TeleOp(name = "Red Solo TeleOp", group = "TeleOp")
public class RedSoloTeleOp extends SoloTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
