package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;

// puts it on the auto list. preselectTeleOp picks the teleop for you after auto
@Autonomous(name = "Auto_RedAudience", group = "Match", preselectTeleOp = "TeleOp_Red")
public class Auto_RedAudience extends Auto_MatchBase {
    // constructor, runs when you pick this on the driver station
    public Auto_RedAudience() {
        // red, which path, faces 90 degrees (the far wall), our hive starts up
        super(true, Constants.RED_AUDIENCE_PATH, 90, true);
    }
}
