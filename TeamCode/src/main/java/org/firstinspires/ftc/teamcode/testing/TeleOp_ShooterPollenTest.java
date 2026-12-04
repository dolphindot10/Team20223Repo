package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// same as TeleOp_ShooterFeedTest but only pollen
// triangle and circle do nothing here
@TeleOp(name = "TeleOp_ShooterPollenTest", group = "Testing")
public class TeleOp_ShooterPollenTest extends TeleOp_ShooterFeedTest {

    public TeleOp_ShooterPollenTest() {
        pollenOnly = true;
    }
}
