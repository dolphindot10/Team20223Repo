package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// WHAT THIS IS FOR
// check which way the indexer spins and find a good speed for it
//
// BUTTONS (controller 1)
// hold right trigger = spin forward
// hold left trigger = spin backward
// dpad up/down = power +0.1/-0.1
//
// "power" = how hard the motor pushes. 0 = off, 1 = full power

// @TeleOp puts this on the driver hub list. name = what you see, group = which folder
@TeleOp(name = "TeleOp_IndexerTest", group = "Testing")
public class TeleOp_IndexerTest extends OpMode {

    // the indexer subsystem does the motor stuff, this file just tells it what to do
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    // the power we use when a trigger is held. starts at the number in Constants (0.5)
    private double power = Constants.INDEXER_START_POWER;

    // what each button was doing LAST loop
    // we need this so holding a button only counts as 1 press
    private boolean lastUp, lastDown;

    // the time of the last loop, so we can show how long each loop takes
    private long lastLoopNs = 0;

    // init() runs ONCE when you press INIT on the driver hub
    @Override
    public void init() {
        // bulk reads: the hub sends all its sensor numbers at once, way faster loops
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find the indexer motor in the config and set it up
        indexer.init(hardwareMap);
    }

    // loop() runs OVER AND OVER (about 50+ times a second) after you press START
    @Override
    public void loop() {
        //BUTTONS
        // pressed NOW but NOT last loop = a new press. holding doesnt keep adding
        if (gamepad1.dpad_up && !lastUp) power += 0.1;
        if (gamepad1.dpad_down && !lastDown) power -= 0.1;

        // remember the buttons for next loop
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // keep power between 0 and 1
        // its never negative here, the triggers pick forward or backward
        power = Math.max(0, Math.min(1, power));

        //INDEXER
        // more than halfway pressed counts as pressed
        // right = forward (+ power), left = backward (- power), neither = stop
        if (gamepad1.right_trigger > 0.5) {
            indexer.setPower(power);
        } else if (gamepad1.left_trigger > 0.5) {
            indexer.setPower(-power); // the minus makes it spin the other way
        } else {
            indexer.stop();
        }

        //SCREEN
        // how long since the last loop, in milliseconds (1000 ms = 1 second)
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // warn if the motor isnt in the config instead of crashing
        if (!indexer.isConnected()) telemetry.addLine("NO INDEXER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");

        // what shows on the driver hub. "%.1f" = 1 decimal, "%.0f" = no decimals
        telemetry.addData("Power", "%.1f", power);                 // the power a trigger will use
        telemetry.addData("Running", "%.1f", indexer.getPower());  // what its doing right now (- = backward)
        telemetry.addData("Actual RPM", "%.0f", indexer.getRpm()); // how fast its really spinning
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update(); // nothing shows on the screen until this
    }

    // stop() runs ONCE when you press STOP. turn the motor off
    @Override
    public void stop() {
        indexer.stop();
    }
}
