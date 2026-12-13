package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;

import org.firstinspires.ftc.teamcode.utils.Constants;

@TeleOp(name = "FlywheelTest", group = "Testing")
public class TeleOp_FlywheelTest extends OpMode {
    private final FlywheelSubsystem flywheel = new FlywheelSubsystem();

    private double targetRpm = Constants.FLYWHEEL_START_RPM;

    private boolean on = false;

    private boolean lastA, lastUp, lastDown, lastLeft, lastRight;

    private long lastLoopNs = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        flywheel.init(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.a && !lastA) on = !on;

        if (gamepad1.dpad_up && !lastUp) targetRpm += 100;
        if (gamepad1.dpad_down && !lastDown) targetRpm -= 100;
        if (gamepad1.dpad_right && !lastRight) targetRpm += 25;
        if (gamepad1.dpad_left && !lastLeft) targetRpm -= 25;

        lastA = gamepad1.a;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        targetRpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, targetRpm));

        if (on) {
            flywheel.setRpm(targetRpm);
        } else {
            flywheel.stop();
        }

        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!flywheel.isConnected()) telemetry.addLine("NO FLYWHEEL MOTOR: add " + Constants.FLYWHEEL_MOTOR_NAME + " to the config");

        telemetry.addData("Flywheel", on ? "ON" : "off (press A)");

        telemetry.addData("Target RPM", "%.0f", targetRpm);

        telemetry.addData("Actual RPM", "%.0f", flywheel.getRpm());

        telemetry.addData("Difference", "%.0f", flywheel.getRpm() - (on ? targetRpm : 0));

        telemetry.addData("Loop ms", "%.1f", loopMs);

        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel.stop();
    }
}
