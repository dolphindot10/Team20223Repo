package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;

import org.firstinspires.ftc.teamcode.utils.Constants;

// test for the flywheels, one at a time. feed balls by hand
@TeleOp(name = "FlywheelTest", group = "Testing")
public class TeleOp_FlywheelTest extends OpMode {
    // both flywheels, and the one we picked
    private final FlywheelSubsystem pollen = new FlywheelSubsystem(Constants.POLLEN_FLYWHEEL_NAME, Constants.POLLEN_FLYWHEEL_REVERSED);
    private final FlywheelSubsystem nectar = new FlywheelSubsystem(Constants.NECTAR_FLYWHEEL_NAME, Constants.NECTAR_FLYWHEEL_REVERSED);
    // this one points at pollen or nectar, so the code below works for both
    private FlywheelSubsystem flywheel = pollen;

    // the speed to spin at
    private double targetRpm = Constants.FLYWHEEL_START_RPM;

    // is it spinning
    private boolean on = false;

    // buttons from the last loop
    private boolean lastA, lastUp, lastDown, lastLeft, lastRight;

    private long lastLoopNs = 0;

    // for timing how long it takes to get to speed
    private long startNs = 0;
    private double secondsToSpeed = 0;

    // runs once on INIT
    @Override
    public void init() {
        // faster sensor reading
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find both motors
        pollen.init(hardwareMap);
        nectar.init(hardwareMap);
    }

    // runs over and over after START
    @Override
    public void loop() {
        // L1 = pollen, R1 = nectar
        if (gamepad1.left_bumper && flywheel != pollen) pick(pollen);
        if (gamepad1.right_bumper && flywheel != nectar) pick(nectar);

        // cross = on / off, and restart the timer
        if (gamepad1.a && !lastA) {
            // flips between on and off
            on = !on;
            startNs = System.nanoTime();
            secondsToSpeed = 0;
        }

        // up / down = 100 rpm, right / left = 25 rpm
        if (gamepad1.dpad_up && !lastUp) targetRpm += 100;
        if (gamepad1.dpad_down && !lastDown) targetRpm -= 100;
        if (gamepad1.dpad_right && !lastRight) targetRpm += 25;
        if (gamepad1.dpad_left && !lastLeft) targetRpm -= 25;

        // remember the buttons
        lastA = gamepad1.a;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // keep it from 0 to the max
        targetRpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, targetRpm));

        // spin or stop
        if (on) {
            flywheel.setRpm(targetRpm);
        } else {
            flywheel.stop();
        }

        long now = System.nanoTime();
        // just got to speed for the first time, save how long it took
        // == 0 means we havent saved it yet
        if (on && secondsToSpeed == 0 && flywheel.getRpm() >= targetRpm - Constants.FLYWHEEL_READY_RPM) {
            secondsToSpeed = (now - startNs) / 1e9;
        }
        // loop time
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!flywheel.isConnected()) telemetry.addLine("NO FLYWHEEL MOTOR: add " + flywheel.getName() + " to the config");

        // words on the screen
        telemetry.addData("Picked (LB pollen, RB nectar)", flywheel.getName());

        telemetry.addData("Flywheel", on ? "ON" : "off (press A)");

        telemetry.addData("Target RPM", "%.0f", targetRpm);

        telemetry.addData("Actual RPM", "%.0f", flywheel.getRpm());

        // minus = too slow, plus = too fast. close to 0 is good
        telemetry.addData("Difference", "%.0f", flywheel.getRpm() - (on ? targetRpm : 0));

        telemetry.addData("Seconds to get to speed", "%.1f", secondsToSpeed);

        telemetry.addData("Loop ms", "%.1f", loopMs);

        telemetry.update();
    }

    // stop the old one before switching
    // it also turns off, so you press cross again for the other one
    private void pick(FlywheelSubsystem next) {
        flywheel.stop();
        on = false;
        flywheel = next;
    }

    // runs once on STOP
    @Override
    public void stop() {
        pollen.stop();
        nectar.stop();
    }
}
