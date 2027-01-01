package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;

@Autonomous(name = "Auto_BlueAudience", group = "Match", preselectTeleOp = "TeleOp_Blue")
public class Auto_BlueAudience extends Auto_MatchBase {
    public Auto_BlueAudience() {
        super(false, Constants.BLUE_AUDIENCE_PATH, 90, false);
    }
}
