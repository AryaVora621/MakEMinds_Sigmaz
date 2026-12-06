package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import commands.field.Alliance;

/** Match driving for the BLUE alliance. Buttons and behaviour are in {@link TwoPlayerTeleOp}. */
@TeleOp(name = "Blue TeleOp", group = "TeleOp")
public class BlueTeleOp extends TwoPlayerTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
