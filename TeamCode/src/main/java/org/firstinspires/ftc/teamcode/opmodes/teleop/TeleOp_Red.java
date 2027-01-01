package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// the name on the driver station
@TeleOp(name = "TeleOp_Red", group = "Match")
// extends TeleOp_MatchBase = it does everything in that file
public class TeleOp_Red extends TeleOp_MatchBase {
    // constructor, runs when you pick this on the driver station
    public TeleOp_Red() {
        // true = red. super means call the one in TeleOp_MatchBase
        super(true);
    }
}
