package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;

@Autonomous(name = "Auto_RedAudience", group = "Match", preselectTeleOp = "TeleOp_Red")
public class Auto_RedAudience extends Auto_MatchBase {
    public Auto_RedAudience() {
        super(true, Constants.RED_AUDIENCE_PATH, 90, true);
    }
}
