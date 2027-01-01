package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;

// puts it on the auto list. preselectTeleOp picks the teleop for you after auto
@Autonomous(name = "Auto_RedFar", group = "Match", preselectTeleOp = "TeleOp_Red")
public class Auto_RedFar extends Auto_MatchBase {
    // constructor, runs when you pick this on the driver station
    public Auto_RedFar() {
        // red, which path, faces 270 degrees (the audience), our hive starts down
        super(true, Constants.RED_FAR_PATH, 270, false);
    }
}
