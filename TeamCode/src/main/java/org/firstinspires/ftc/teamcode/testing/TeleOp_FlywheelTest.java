// #####################################################################################
// #                                                                                   #
// #   TELEOP_FLYWHEELTEST   (shows up on the driver hub as "FlywheelTest")            #
// #   READ THIS AFTER the two subsystem files                                         #
// #   (any java word you forget is explained in PART 3 of IndexerSubsystem.java)      #
// #                                                                                   #
// #####################################################################################
//
// ======================================================================================
// PART 1: WHAT IS THIS TEST FOR?
// ======================================================================================
//
//   finding which flywheel SPEED shoots the ball into the hive.
//   ONLY the flywheel motor needs to be plugged in. nothing else.
//
//   how to use it:
//     1. press A -> the flywheel spins up
//     2. wait until "Difference" on the screen is close to 0 (the wheel is up to speed)
//     3. push a ball into the wheel BY HAND (use something to push it, keep fingers out!)
//     4. watch where the ball goes:
//          too short -> dpad up (faster)
//          too far   -> dpad down (slower)
//     5. write down the rpm that worked AND how far from the hive you were
//
// ======================================================================================
// PART 2: BUTTONS (controller 1)
// ======================================================================================
//
//   A            = flywheel on / off
//   dpad up      = target speed +100 rpm   (big step)
//   dpad down    = target speed -100 rpm
//   dpad right   = target speed +25 rpm    (small step, for fine tuning)
//   dpad left    = target speed -25 rpm
//
// ======================================================================================
// PART 3: WHAT IS AN OPMODE?
// ======================================================================================
//
//   an opmode is a PROGRAM you pick on the driver hub and run.
//
//   it has 3 methods (saved lists of instructions). WE never run them ourselves.
//   the DRIVER HUB runs them when you press its buttons:
//
//     you press INIT   ->  driver hub runs  init()   ONE time      (get ready)
//     you press START  ->  driver hub runs  loop()   OVER AND OVER (50+ times a second!)
//     you press STOP   ->  driver hub runs  stop()   ONE time      (turn everything off)
//
//   loop() is like a flipbook. every page it does the same 3 things:
//     1. look at the controller
//     2. tell the motor what to do
//     3. update the screen
//   it flips so fast it looks smooth, like a video.
//
// ======================================================================================
// NOW THE ACTUAL CODE STARTS
// ======================================================================================


// the folder this file lives in (the testing folder)
package org.firstinspires.ftc.teamcode.testing;


// ------------------------------------------------------------------------------------
// IMPORTS = borrowed tools
// ------------------------------------------------------------------------------------

// LynxModule = FIRSTs weird name for a HUB (control hub / expansion hub). used for the speed trick in init()
import com.qualcomm.hardware.lynx.LynxModule;

// OpMode = FIRSTs blank opmode form, with blanks called init, loop and stop. we fill them in
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

// TeleOp = the @TeleOp tag that puts this program on the driver hub list
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// OUR flywheel remote (subsystems/FlywheelSubsystem.java)
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;

// OUR numbers file (utils/Constants.java)
import org.firstinspires.ftc.teamcode.utils.Constants;


// ------------------------------------------------------------------------------------
// THE @TeleOp TAG
// ------------------------------------------------------------------------------------
// tells the driver hub: "put this program in the TeleOp list"
//   name  = what you see in the list on the driver hub
//   group = which group its sorted into. all our tests go in "Testing"
// WITHOUT THIS TAG the code still builds, but it NEVER shows up on the driver hub
@TeleOp(name = "FlywheelTest", group = "Testing")

// ------------------------------------------------------------------------------------
// THE CLASS (blueprint) STARTS HERE. it ends at the very last } in the file
// ------------------------------------------------------------------------------------
// "extends OpMode" = we got a copy of FIRSTs blank opmode form.
// that copy comes with 3 free things we use below:
//   gamepad1     = controller 1. we read its buttons, like  gamepad1.a
//   telemetry    = the driver hub screen. we write text on it
//   hardwareMap  = the robots list of parts (the config)
public class TeleOp_FlywheelTest extends OpMode {


    // ================================================================================
    // THE BOXES (variables) this program remembers the WHOLE time its running
    // ================================================================================

    // BOX: our flywheel remote.
    //   new FlywheelSubsystem() = build a real remote from the FlywheelSubsystem blueprint
    //   flywheel                = the name of our remote. we press its buttons like  flywheel.stop()
    //   final                   = this box always holds this same remote. we never swap it
    private final FlywheelSubsystem flywheel = new FlywheelSubsystem();

    // BOX: the speed we WANT the wheel to spin.
    //   starts at FLYWHEEL_START_RPM from Constants (3000).
    //   the dpad changes it.
    private double targetRpm = Constants.FLYWHEEL_START_RPM;

    // BOX: is the flywheel turned on?
    //   boolean = only true or false
    //   starts false (off), so the wheel doesnt suddenly spin when you press START
    //   the A button flips it
    private boolean on = false;

    // BOXES: what each button was doing LAST time through loop()
    //   true = it was pressed last time, false = it wasnt
    //
    // WHY WE NEED THESE:
    //   loop() runs 50 times a second. one quick tap on dpad up lasts about 5 loops.
    //   if we just said "if dpad up is pressed, add 100", one tap would add 100 FIVE times = 500!
    //   so instead we say "if its pressed NOW, but was NOT pressed LAST time" = you JUST pressed it.
    //   that only happens on the very first loop of the press. so one tap = one +100.
    //
    // (writing 5 names with commas makes 5 separate boxes in one line)
    private boolean lastA, lastUp, lastDown, lastLeft, lastRight;

    // BOX: the clock time of the last loop, for the loop-time stopwatch (see the SCREEN part)
    //   long = a box for REALLY big whole numbers
    private long lastLoopNs = 0;


    // ================================================================================
    // init()  -  the driver hub runs this ONE time when you press INIT
    // ================================================================================
    //
    // @Override = a SPELLING CHECK.
    //   it tells java "this is one of the OpMode forms blanks (init), make sure i spelled it right".
    //   if you typo it as  innit  you get a red error right away, instead of your code
    //   silently never running.
    @Override
    public void init() {

        // SPEED TRICK (bulk reads). copy-paste, every opmode has it.
        //   reading the motor speed means asking the hub a question over a wire. slow.
        //   AUTO mode = the hub sends EVERYTHING in one trip per loop, like grabbing all your
        //   groceries in one trip instead of driving back for each item.
        //   "for (LynxModule hub : ...)" = do the line inside for EACH hub on the robot
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // press our flywheel remotes init button.
        // we hand it hardwareMap (the list of parts) so it can find "flywheel_motor"
        flywheel.init(hardwareMap);
    }


    // ================================================================================
    // loop()  -  the driver hub runs this OVER AND OVER after you press START
    // every time through: 1. buttons -> 2. motor -> 3. screen
    // ================================================================================
    @Override
    public void loop() {

        // --------------------------------------------------------------------------
        //BUTTONS
        // --------------------------------------------------------------------------
        //
        // every line here has the same shape:
        //     if (button is pressed NOW  &&  was NOT pressed last time)  do the thing;
        //
        //   gamepad1.a   = is A pressed right now? (true or false)
        //   &&           = AND. both sides have to be true
        //   !lastA       = was it NOT pressed last time?  (! means NOT. it flips true and false)
        //   both true    = you JUST pressed it. do the thing ONE time

        // A: flip the flywheel on/off
        //   on = !on   means "put the OPPOSITE of whats in the on box, back in the on box"
        //     was false (off) -> becomes true (on)
        //     was true (on)   -> becomes false (off)
        if (gamepad1.a && !lastA) on = !on;

        // dpad: change the target speed
        //   targetRpm += 100   is short for   targetRpm = targetRpm + 100   (add 100)
        //   targetRpm -= 100   is short for   targetRpm = targetRpm - 100   (take away 100)
        if (gamepad1.dpad_up && !lastUp) targetRpm += 100;
        if (gamepad1.dpad_down && !lastDown) targetRpm -= 100;
        if (gamepad1.dpad_right && !lastRight) targetRpm += 25;
        if (gamepad1.dpad_left && !lastLeft) targetRpm -= 25;

        // remember what every button is doing NOW, so NEXT loop can compare
        lastA = gamepad1.a;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // keep the target between 0 and 6000 (the motor cant go faster than 6000)
        //   Math.min(6000, targetRpm) = whichever is SMALLER.  6100 -> 6000
        //   Math.max(0, ...)          = whichever is BIGGER.   -100 -> 0
        //   so no matter how many times you press, it stays between 0 and 6000
        targetRpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, targetRpm));

        // --------------------------------------------------------------------------
        //FLYWHEEL
        // --------------------------------------------------------------------------
        //
        // if on  -> press the remotes setRpm button with our target speed
        //           (the remote does all the rpm -> ticks math, see FlywheelSubsystem)
        // else   -> press the remotes stop button (the wheel coasts down slowly, thats normal)
        if (on) {
            flywheel.setRpm(targetRpm);
        } else {
            flywheel.stop();
        }

        // --------------------------------------------------------------------------
        //SCREEN
        // --------------------------------------------------------------------------

        // LOOP TIME STOPWATCH (copy-paste, every opmode has it)
        //   like timing laps at a race: look at the clock every lap, subtract the last time.
        //   now                = the clock right now (in nanoseconds = billionths of a second)
        //   now - lastLoopNs   = how long since the last loop
        //   / 1e6              = divide by 1,000,000 to turn nanoseconds into milliseconds
        //   lastLoopNs == 0 ? 0 : ...  = very first loop has no "last time", so just show 0
        //   lastLoopNs = now   = remember this time for next loop
        // small number (5-20 ms) = good.  big number (50+ ms) = robot feels laggy
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // WARNING if the flywheel motor isnt in the config
        //   !flywheel.isConnected()  = "the flywheel is NOT connected"
        //   the + signs glue the words together into one sentence:
        //     "NO FLYWHEEL MOTOR: add flywheel_motor to the config"
        if (!flywheel.isConnected()) telemetry.addLine("NO FLYWHEEL MOTOR: add " + Constants.FLYWHEEL_MOTOR_NAME + " to the config");

        // THE LINES ON THE DRIVER HUB SCREEN
        //   telemetry.addData("Label", ...)  shows a line like    Label : value
        //   "%.0f" = show the number with NO decimals (2999.7 shows as 3000)
        //   "%.1f" = show it with 1 decimal (12.3)

        // "on ? "ON" : "off (press A)""  =  is it on? -> show ON.  not on? -> show "off (press A)"
        telemetry.addData("Flywheel", on ? "ON" : "off (press A)");

        // the speed we WANT
        telemetry.addData("Target RPM", "%.0f", targetRpm);

        // the speed its REALLY going (the remote measures it with the encoder)
        telemetry.addData("Actual RPM", "%.0f", flywheel.getRpm());

        // Actual minus Target.  close to 0 = up to speed, ready to shoot.
        //   big minus number = still too slow, wait.
        //   (when its off, we compare to 0 instead, thats the "on ? targetRpm : 0" part)
        telemetry.addData("Difference", "%.0f", flywheel.getRpm() - (on ? targetRpm : 0));

        // the loop time from the stopwatch above
        telemetry.addData("Loop ms", "%.1f", loopMs);

        // NOTHING shows on the screen until this line. it sends everything above at once
        telemetry.update();
    }
    // ^ end of loop(). the driver hub immediately runs it again from the top


    // ================================================================================
    // stop()  -  the driver hub runs this ONE time when you press STOP
    // ================================================================================
    // always turn motors off here, so nothing keeps spinning after the program ends
    @Override
    public void stop() {
        flywheel.stop();
    }
}
// ^ end of the whole TeleOp_FlywheelTest blueprint
