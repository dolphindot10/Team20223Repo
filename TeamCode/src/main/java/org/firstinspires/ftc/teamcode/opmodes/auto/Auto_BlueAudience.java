package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;

// puts it on the auto list. preselectTeleOp picks the teleop for you after auto
@Autonomous(name = "Auto_BlueAudience", group = "Match", preselectTeleOp = "TeleOp_Blue")
public class Auto_BlueAudience extends Auto_MatchBase {
    // constructor, runs when you pick this on the driver station
    public Auto_BlueAudience() {
        // false = blue, which path, faces 90 degrees (the far wall), our hive starts down
        super(false, Constants.BLUE_AUDIENCE_PATH, 90, false);
    }
}
