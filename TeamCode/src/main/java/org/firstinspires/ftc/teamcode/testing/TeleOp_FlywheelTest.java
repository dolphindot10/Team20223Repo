package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;

import org.firstinspires.ftc.teamcode.utils.Constants;

@TeleOp(name = "FlywheelTest", group = "Testing")
public class TeleOp_FlywheelTest extends OpMode {
    private final FlywheelSubsystem pollen = new FlywheelSubsystem(Constants.POLLEN_FLYWHEEL_NAME, Constants.POLLEN_FLYWHEEL_REVERSED);
    private final FlywheelSubsystem nectar = new FlywheelSubsystem(Constants.NECTAR_FLYWHEEL_NAME, Constants.NECTAR_FLYWHEEL_REVERSED);
    private FlywheelSubsystem flywheel = pollen;

    private double targetRpm = Constants.FLYWHEEL_START_RPM;

    private boolean on = false;

    private boolean lastA, lastUp, lastDown, lastLeft, lastRight;

    private long lastLoopNs = 0;

    private long startNs = 0;
    private double secondsToSpeed = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        pollen.init(hardwareMap);
        nectar.init(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.left_bumper && flywheel != pollen) pick(pollen);
        if (gamepad1.right_bumper && flywheel != nectar) pick(nectar);

        if (gamepad1.a && !lastA) {
            on = !on;
            startNs = System.nanoTime();
            secondsToSpeed = 0;
        }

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
        if (on && secondsToSpeed == 0 && flywheel.getRpm() >= targetRpm - Constants.FLYWHEEL_READY_RPM) {
            secondsToSpeed = (now - startNs) / 1e9;
        }
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!flywheel.isConnected()) telemetry.addLine("NO FLYWHEEL MOTOR: add " + flywheel.getName() + " to the config");

        telemetry.addData("Picked (LB pollen, RB nectar)", flywheel.getName());

        telemetry.addData("Flywheel", on ? "ON" : "off (press A)");

        telemetry.addData("Target RPM", "%.0f", targetRpm);

        telemetry.addData("Actual RPM", "%.0f", flywheel.getRpm());

        telemetry.addData("Difference", "%.0f", flywheel.getRpm() - (on ? targetRpm : 0));

        telemetry.addData("Seconds to get to speed", "%.1f", secondsToSpeed);

        telemetry.addData("Loop ms", "%.1f", loopMs);

        telemetry.update();
    }

    private void pick(FlywheelSubsystem next) {
        flywheel.stop();
        on = false;
        flywheel = next;
    }

    @Override
    public void stop() {
        pollen.stop();
        nectar.stop();
    }
}
