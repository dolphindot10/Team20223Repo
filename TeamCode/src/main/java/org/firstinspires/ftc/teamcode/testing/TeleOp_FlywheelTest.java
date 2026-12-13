// =====================================================================================
// TELEOP_FLYWHEELTEST  (read this LAST. it works just like TeleOp_IndexerTest)
// =====================================================================================
//
// WHAT DOES THIS ONE DO?
//   helps you find which flywheel SPEED shoots the ball into the hive.
//   1. press A to spin up the flywheel
//   2. hold right trigger so the indexer pushes a ball in
//   3. watch where the ball goes
//   4. too short? dpad up for more speed. too far? dpad down for less
//   5. write down the rpm that worked (and how far from the hive you were)
//
// BUTTONS (controller 1)
//   A                   = flywheel on / off
//   dpad up / down      = target speed +100 / -100 rpm   (big steps)
//   dpad right / left   = target speed +25 / -25 rpm     (small steps, for fine tuning)
//   hold right trigger  = indexer pushes a ball into the flywheel
//
// WORDS
//   rpm         = rotations per minute (how many full spins in 1 minute)
//   Target RPM  = the speed we WANT
//   Actual RPM  = the speed its REALLY going (measured by the motor's encoder)
//   Difference  = Actual minus Target. close to 0 = good. ONLY shoot when its close to 0!
//                 after a shot the wheel slows down for a moment. wait for it to come back
//
// HOW AN OPMODE RUNS (same as every opmode)
//   INIT  -> init() runs ONE time
//   START -> loop() runs OVER AND OVER (50+ times a second)
//   STOP  -> stop() runs ONE time
//
// if something here doesnt make sense, its probably explained in more detail
// in TeleOp_IndexerTest.java (same tricks)
// =====================================================================================


// which folder this file lives in
package org.firstinspires.ftc.teamcode.testing;

// borrowed tools
import com.qualcomm.hardware.lynx.LynxModule;           // the hubs (for the bulk read trick)
import com.qualcomm.robotcore.eventloop.opmode.OpMode;  // the basic opmode recipe
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;  // the @TeleOp tag

// our own files
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;  // flywheel remote control
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;   // indexer remote control
import org.firstinspires.ftc.teamcode.utils.Constants;               // our numbers


// put it in the driver hub list, in the "Testing" group
@TeleOp(name = "TeleOp_FlywheelTest", group = "Testing")

// extends OpMode = we get gamepad1, telemetry and hardwareMap for free
public class TeleOp_FlywheelTest extends OpMode {

    // ---------------------------------------------------------------------------------
    // VARIABLES (boxes that remember stuff the whole time the opmode is running)
    // ---------------------------------------------------------------------------------

    // the two "remote controls". this test uses BOTH parts of the robot
    private final FlywheelSubsystem flywheel = new FlywheelSubsystem();
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    // the speed we WANT. starts at FLYWHEEL_START_RPM from Constants (3000)
    private double targetRpm = Constants.FLYWHEEL_START_RPM;

    // is the flywheel turned on?  true = spinning,  false = off.  starts off (safe)
    private boolean on = false;

    // what each button was doing LAST loop. so one tap = one change, not 5
    // (the full explanation is in TeleOp_IndexerTest.java)
    private boolean lastA, lastUp, lastDown, lastLeft, lastRight;

    // time of the last loop, for showing how long each loop takes
    private long lastLoopNs = 0;


    // ---------------------------------------------------------------------------------
    // init()  -  runs ONE time when you press INIT
    // ---------------------------------------------------------------------------------
    @Override
    public void init() {

        // bulk reads: each hub sends all its numbers at once = faster loops
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // tell both subsystems to find their motors and get ready
        flywheel.init(hardwareMap);
        indexer.init(hardwareMap);
    }


    // ---------------------------------------------------------------------------------
    // loop()  -  runs OVER AND OVER after START (50+ times a second)
    // every time: read buttons -> move motors -> update the screen
    // ---------------------------------------------------------------------------------
    @Override
    public void loop() {

        //BUTTONS
        // each line: "is it pressed NOW (&& = and) was it NOT pressed last loop?"
        // = you JUST pressed it. do the thing ONE time.

        // A: flip on/off.  "on = !on" means "on becomes the opposite of what it was"
        //   was false (off) -> becomes true (on)
        //   was true (on)   -> becomes false (off)
        if (gamepad1.a && !lastA) on = !on;

        // dpad: change the target speed.  += adds,  -= takes away
        if (gamepad1.dpad_up && !lastUp) targetRpm += 100;
        if (gamepad1.dpad_down && !lastDown) targetRpm -= 100;
        if (gamepad1.dpad_right && !lastRight) targetRpm += 25;
        if (gamepad1.dpad_left && !lastLeft) targetRpm -= 25;

        // save what every button is doing NOW, for next loop to compare
        lastA = gamepad1.a;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // keep the target between 0 and FLYWHEEL_MAX_RPM (6000, the motor cant go faster)
        //   Math.min(6000, targetRpm) = the smaller one. 6100 becomes 6000
        //   Math.max(0, ...)          = the bigger one.  -100 becomes 0
        targetRpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, targetRpm));

        //FLYWHEEL
        // on  -> spin at the target speed (the subsystem does the rpm -> ticks math)
        // off -> stop (it coasts down slowly, thats normal)
        if (on) {
            flywheel.setRpm(targetRpm);
        } else {
            flywheel.stop();
        }

        //INDEXER
        // right trigger squeezed more than halfway -> push a ball in
        // at INDEXER_START_POWER from Constants (0.5). change that number after the indexer test
        if (gamepad1.right_trigger > 0.5) {
            indexer.setPower(Constants.INDEXER_START_POWER);
        } else {
            indexer.stop();
        }

        //SCREEN
        // loop time in milliseconds (explained in TeleOp_IndexerTest.java)
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // warnings if a motor isnt in the config (instead of crashing)
        //   ! = NOT.  + glues words together
        if (!flywheel.isConnected()) telemetry.addLine("NO FLYWHEEL MOTOR: add " + Constants.FLYWHEEL_MOTOR_NAME + " to the config");
        if (!indexer.isConnected()) telemetry.addLine("NO INDEXER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");

        // what shows on the driver hub
        //   on ? "ON" : "off (press A)"  =  is it on? show "ON", otherwise show "off (press A)"
        //   "%.0f" = show the number with no decimals (2999.7 shows as 3000)
        telemetry.addData("Flywheel", on ? "ON" : "off (press A)");
        telemetry.addData("Target RPM", "%.0f", targetRpm);          // what we WANT
        telemetry.addData("Actual RPM", "%.0f", flywheel.getRpm());   // what its REALLY doing

        // Difference = actual - target.
        //   when its off, we compare to 0 instead of the target (thats the "on ? targetRpm : 0" part)
        //   near 0 = ready to shoot.  big minus number = still too slow, wait
        telemetry.addData("Difference", "%.0f", flywheel.getRpm() - (on ? targetRpm : 0));

        // is the right trigger feeding a ball?
        telemetry.addData("Indexer", gamepad1.right_trigger > 0.5 ? "FEEDING" : "stopped");
        telemetry.addData("Loop ms", "%.1f", loopMs);

        // send everything to the screen (nothing shows without this)
        telemetry.update();
    }
    // end of loop(). goes right back to the top and does it again


    // ---------------------------------------------------------------------------------
    // stop()  -  runs ONE time when you press STOP. turn everything off
    // ---------------------------------------------------------------------------------
    @Override
    public void stop() {
        flywheel.stop();
        indexer.stop();
    }
}
// end of the whole TeleOp_FlywheelTest
