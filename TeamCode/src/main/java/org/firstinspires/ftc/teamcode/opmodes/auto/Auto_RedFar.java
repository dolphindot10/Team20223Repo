package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;

@Autonomous(name = "Auto_RedFar", group = "Match", preselectTeleOp = "TeleOp_Red")
public class Auto_RedFar extends Auto_MatchBase {
    public Auto_RedFar() {
        super(true, Constants.RED_FAR_PATH, 270, false);
    }
}
