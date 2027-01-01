package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// the name on the driver station
@TeleOp(name = "TeleOp_Blue", group = "Match")
// extends TeleOp_MatchBase = it does everything in that file
public class TeleOp_Blue extends TeleOp_MatchBase {
    // constructor, runs when you pick this on the driver station
    public TeleOp_Blue() {
        // false = blue
        // everything else is exactly the same as red
        super(false);
    }
}
