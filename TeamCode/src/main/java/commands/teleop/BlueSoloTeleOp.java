package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import commands.field.Alliance;

/** One-driver match program for the BLUE alliance. Buttons and behaviour are in {@link SoloTeleOp}. */
@TeleOp(name = "Blue Solo TeleOp", group = "TeleOp")
public class BlueSoloTeleOp extends SoloTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
