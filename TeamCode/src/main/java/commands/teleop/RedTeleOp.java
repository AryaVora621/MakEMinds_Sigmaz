package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import commands.field.Alliance;

/** Match driving for the RED alliance. Buttons and behaviour are in {@link TwoPlayerTeleOp}. */
@TeleOp(name = "Red TeleOp", group = "TeleOp")
public class RedTeleOp extends TwoPlayerTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
