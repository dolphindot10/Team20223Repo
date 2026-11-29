 package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

// spin the flywheel and change the rpm by 100s
// dpad up = +100, dpad down = -100, B = stop, triangle = flip right motor
@TeleOp(name = "TeleOp_ShooterRpmTest", group = "Testing")
public class TeleOp_ShooterRpmTest extends OpMode {

    ShooterTestSubsystem shooter = new ShooterTestSubsystem();
    ElapsedTime loopTimer = new ElapsedTime();

    // last loop's buttons so one press = one step
    boolean lastUp = false;
    boolean lastDown = false;
    boolean lastTriangle = false;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter.init(hardwareMap);
        telemetry.addLine("dpad up/down = rpm +/-100, B = stop, triangle = flip right motor");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_up && !lastUp) shooter.setRpm(shooter.getTargetRpm() + TestConstants.RPM_STEP);
        if (gamepad1.dpad_down && !lastDown) shooter.setRpm(shooter.getTargetRpm() - TestConstants.RPM_STEP);
        if (gamepad1.b) shooter.stop();
        // flipping stops the wheel first, press dpad up again after
        if (gamepad1.triangle && !lastTriangle) shooter.flipRight();
        lastTriangle = gamepad1.triangle;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        double leftRpm = shooter.getLeftRpm();
        double rightRpm = shooter.getRightRpm();

        telemetry.addData("Right motor", shooter.isRightReversed() ? "REVERSED" : "forward");
        telemetry.addData("Target rpm", "%.0f", shooter.getTargetRpm());
        telemetry.addData("Left rpm", "%.0f", leftRpm);
        telemetry.addData("Right rpm", "%.0f", rightRpm);
        // big number here = motors not synced (or one encoder unplugged)
        telemetry.addData("Left - right", "%.0f", leftRpm - rightRpm);
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
    }
}
