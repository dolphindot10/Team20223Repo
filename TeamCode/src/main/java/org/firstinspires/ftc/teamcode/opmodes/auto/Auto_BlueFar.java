package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;

@Autonomous(name = "Auto_BlueFar", group = "Match", preselectTeleOp = "TeleOp_Blue")
public class Auto_BlueFar extends Auto_MatchBase {
    public Auto_BlueFar() {
        super(false, Constants.BLUE_FAR_PATH, 270, true);
    }
}
