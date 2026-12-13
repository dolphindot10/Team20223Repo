package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// WHAT THIS IS FOR
// a test to find which rpm shoots the ball into the hive
// you change the speed with the controller, shoot a ball, and see if it goes in
//
// BUTTONS (controller 1)
// A = flywheel on/off
// dpad up/down = target rpm +100/-100 (big steps)
// dpad right/left = target rpm +25/-25 (small steps)
// hold right trigger = indexer pushes a ball into the flywheel
//
// "rpm" = rotations per minute = how many full spins the wheel does in 1 minute

// @TeleOp puts this on the driver hub list. name = what you see, group = which folder
@TeleOp(name = "TeleOp_FlywheelTest", group = "Testing")
public class TeleOp_FlywheelTest extends OpMode {

    // the 2 parts of the robot this test uses
    // the subsystem files do the motor stuff, this file just tells them what to do
    private final FlywheelSubsystem flywheel = new FlywheelSubsystem();
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    // the speed we WANT the wheel to spin. starts at the number in Constants (3000)
    private double targetRpm = Constants.FLYWHEEL_START_RPM;

    // true = flywheel spinning, false = stopped. A flips it
    private boolean on = false;

    // what each button was doing LAST loop
    // we need this so holding a button only counts as 1 press
    // without it, holding dpad up for 1 second would add +100 like 50 times
    private boolean lastA, lastUp, lastDown, lastLeft, lastRight;

    // the time of the last loop, so we can show how long each loop takes
    private long lastLoopNs = 0;

    // init() runs ONCE when you press INIT on the driver hub
    @Override
    public void init() {
        // bulk reads: the hub sends all its sensor numbers at once instead of one at a time
        // makes every loop way faster
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find the motors in the config and set them up
        flywheel.init(hardwareMap);
        indexer.init(hardwareMap);
    }

    // loop() runs OVER AND OVER (about 50+ times a second) after you press START
    @Override
    public void loop() {
        //BUTTONS
        // "gamepad1.a && !lastA" means: A is down NOW but was NOT down last loop
        // so it only happens the moment you press, not the whole time you hold it
        if (gamepad1.a && !lastA) on = !on; // ! flips it: true becomes false, false becomes true
        if (gamepad1.dpad_up && !lastUp) targetRpm += 100;      // += 100 means add 100
        if (gamepad1.dpad_down && !lastDown) targetRpm -= 100;  // -= 100 means take away 100
        if (gamepad1.dpad_right && !lastRight) targetRpm += 25;
        if (gamepad1.dpad_left && !lastLeft) targetRpm -= 25;

        // remember what the buttons are doing now, for next loop
        lastA = gamepad1.a;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // keep the target between 0 and the max (6000)
        // Math.min picks the smaller number so it cant go over 6000
        // Math.max picks the bigger number so it cant go under 0
        targetRpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, targetRpm));

        //FLYWHEEL
        // on = spin at the target speed, off = stop
        if (on) {
            flywheel.setRpm(targetRpm);
        } else {
            flywheel.stop();
        }

        //INDEXER
        // the trigger goes from 0 (not pressed) to 1 (all the way)
        // more than halfway pressed = feed a ball
        if (gamepad1.right_trigger > 0.5) {
            indexer.setPower(Constants.INDEXER_START_POWER);
        } else {
            indexer.stop();
        }

        //SCREEN
        // how long since the last loop, in milliseconds (1000 ms = 1 second)
        // nanoTime is in nanoseconds, dividing by 1e6 (1 million) turns it into ms
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // warn if a motor isnt in the config instead of crashing
        if (!flywheel.isConnected()) telemetry.addLine("NO FLYWHEEL MOTOR: add " + Constants.FLYWHEEL_MOTOR_NAME + " to the config");
        if (!indexer.isConnected()) telemetry.addLine("NO INDEXER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");

        // what shows on the driver hub
        // "%.0f" means show the number with 0 decimals, so 2999.7 shows as 3000
        telemetry.addData("Flywheel", on ? "ON" : "off (press A)");
        telemetry.addData("Target RPM", "%.0f", targetRpm);              // what we asked for
        telemetry.addData("Actual RPM", "%.0f", flywheel.getRpm());       // what its really doing
        telemetry.addData("Difference", "%.0f", flywheel.getRpm() - (on ? targetRpm : 0)); // close to 0 = good
        telemetry.addData("Indexer", gamepad1.right_trigger > 0.5 ? "FEEDING" : "stopped");
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update(); // nothing shows on the screen until this
    }

    // stop() runs ONCE when you press STOP. turn everything off
    @Override
    public void stop() {
        flywheel.stop();
        indexer.stop();
    }
}
