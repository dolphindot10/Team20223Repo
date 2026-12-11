package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

// spin ONE flywheel motor at a time to check each one alone
// triangle = switch left/right, dpad up/down = rpm +/-100, circle = stop
@TeleOp(name = "TeleOp_ShooterOneMotorTest", group = "Testing")
public class TeleOp_ShooterOneMotorTest extends OpMode {

    ShooterTestSubsystem shooter = new ShooterTestSubsystem();
    ElapsedTime loopTimer = new ElapsedTime();

    boolean useLeft = true;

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
        telemetry.addLine("triangle = switch motor, dpad up/down = rpm +/-100, circle = stop");
        telemetry.update();
    }

    @Override
    public void loop() {
        // switching stops everything and starts back at 0 so nothing jumps
        if (gamepad1.triangle && !lastTriangle) {
            useLeft = !useLeft;
            shooter.stop();
        }
        if (gamepad1.dpad_up && !lastUp) shooter.setOneRpm(useLeft, shooter.getTargetRpm() + TestConstants.RPM_STEP);
        if (gamepad1.dpad_down && !lastDown) shooter.setOneRpm(useLeft, shooter.getTargetRpm() - TestConstants.RPM_STEP);
        if (gamepad1.circle) shooter.stop();
        lastTriangle = gamepad1.triangle;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        telemetry.addData("Running", useLeft ? "LEFT motor" : "RIGHT motor");
        telemetry.addData("Target rpm", "%.0f", shooter.getTargetRpm());
        telemetry.addData("Left rpm", "%.0f", shooter.getLeftRpm());
        telemetry.addData("Right rpm", "%.0f", shooter.getRightRpm());
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
    }
}
