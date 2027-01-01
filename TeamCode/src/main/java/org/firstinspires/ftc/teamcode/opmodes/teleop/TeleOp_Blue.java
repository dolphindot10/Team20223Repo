package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// the name on the driver station
@TeleOp(name = "TeleOp_Blue", group = "Match")
// extends TeleOp_MatchBase = it does everything in that file
public class TeleOp_Blue extends TeleOp_MatchBase {
    public TeleOp_Blue() {
        // false = blue
        super(false);
    }
}
