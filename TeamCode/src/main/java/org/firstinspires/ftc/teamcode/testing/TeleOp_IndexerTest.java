// =====================================================================================
// TELEOP_INDEXERTEST  (read this THIRD, after the two subsystems)
// =====================================================================================
//
// WHAT IS AN OPMODE?
//   an opmode is a program you pick on the driver hub and run.
//   this one shows up in the list as "TeleOp_IndexerTest".
//
// WHAT DOES THIS ONE DO?
//   lets you spin the indexer with the controller, so you can see:
//     - which way it spins (do balls go UP toward the shooter, or the wrong way?)
//     - what power feels right (too slow = balls get stuck, too fast = they fly around)
//
// BUTTONS (controller 1)
//   hold right trigger  = spin forward
//   hold left trigger   = spin backward
//   dpad up             = more power (+0.1)
//   dpad down           = less power (-0.1)
//
// HOW AN OPMODE RUNS (this is the most important part)
//   1. you press INIT   -> init() runs ONE time       (get everything ready)
//   2. you press START  -> loop() runs OVER AND OVER  (about 50+ times every second!)
//   3. you press STOP   -> stop() runs ONE time       (turn everything off)
//
//   loop() is like a flipbook. every page it:
//     looks at the controller -> tells the motor what to do -> updates the screen
//   it does that so fast it looks smooth, like a video.
// =====================================================================================


// which folder this file lives in (its "home address")
package org.firstinspires.ftc.teamcode.testing;

// borrowed tools
import com.qualcomm.hardware.lynx.LynxModule;               // the control hub / expansion hub itself
import com.qualcomm.robotcore.eventloop.opmode.OpMode;      // the basic opmode recipe (init, loop, stop)
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;      // the @TeleOp tag below

// our own files
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;  // the indexer remote control
import org.firstinspires.ftc.teamcode.utils.Constants;              // our numbers


// "@TeleOp(...)" is a tag. it tells the driver hub "put this in the TeleOp list".
//   name  = what you see in the list
//   group = which group it shows up in (we put all tests in "Testing")
@TeleOp(name = "TeleOp_IndexerTest", group = "Testing")

// "extends OpMode" = this file is a kind of OpMode.
// it gets all of OpMode's built-in stuff for free, like:
//   gamepad1      = controller 1 (we read buttons from it)
//   telemetry     = the driver hub screen (we write text to it)
//   hardwareMap   = the robot's list of parts (the config)
public class TeleOp_IndexerTest extends OpMode {

    // ---------------------------------------------------------------------------------
    // VARIABLES (boxes this opmode remembers stuff in, the WHOLE time its running)
    // ---------------------------------------------------------------------------------

    // our indexer "remote control" (the IndexerSubsystem file)
    //   final = this box will always hold this same indexer, we never swap it for another one
    //   new IndexerSubsystem() = make one, following the IndexerSubsystem recipe
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    // the power to use when you hold a trigger.
    // starts at INDEXER_START_POWER from Constants (0.5 = half power)
    private double power = Constants.INDEXER_START_POWER;

    // what dpad up and dpad down were doing LAST time through loop().
    //   boolean = true or false
    //   true  = it was pressed last loop
    //   false = it wasnt
    // WHY WE NEED THESE: loop() runs 50 times a second.
    //   a quick tap on dpad up lasts about 0.1 second = about 5 loops.
    //   without these, ONE tap would add +0.1 five times = +0.5. way too much!
    //   with these, we only add when the button JUST went down (see loop below)
    private boolean lastUp, lastDown;

    // the exact time the last loop happened. used to show how long each loop takes.
    //   long = a really big whole number (times in nanoseconds get huge)
    private long lastLoopNs = 0;


    // ---------------------------------------------------------------------------------
    // init()  -  runs ONE time when you press INIT
    // ---------------------------------------------------------------------------------
    // WHAT IS @Override? (read this, its important)
    //
    // OpMode is like a FORM that FIRST made, with blank spaces to fill in:
    //     init()  = ___________   what to do when INIT is pressed
    //     loop()  = ___________   what to do over and over after START
    //     stop()  = ___________   what to do when STOP is pressed
    //
    // FIRST's version is BLANK. it doesnt know what OUR robot has.
    //   their init() doesnt know we have an indexer, so it cant set one up.
    //   (their stop() is literally empty, it does nothing at all)
    //
    // "extends OpMode" (at the top of the class) = we got a copy of that form.
    // writing our own init() below = filling in the blank with OUR stuff.
    // that is called "overriding": our version replaces their blank one.
    //
    // WHO CALLS init()? not us! the driver hub does.
    //   when you press INIT, the driver hub app goes "run init() on this opmode".
    //   it only knows the name "init". thats why the name has to be EXACTLY init.
    //
    // so what does the @Override tag do? its a SPELLING CHECK.
    //   it tells java: "im filling in one of OpMode's blanks, make sure that blank exists".
    //   if you typo it, like  public void innit()  or  public void Init()  :
    //     WITH @Override    -> red error right away: "theres no blank called innit"
    //     WITHOUT @Override -> no error. java thinks you made a brand new method called innit.
    //                          the driver hub still calls init(), finds FIRST's blank one,
    //                          and your code NEVER RUNS. the motor never gets set up,
    //                          and youd have no idea why. super hard bug to find.
    //   so always put @Override above init(), loop() and stop().
    @Override
    public void init() {

        // BULK READS (a speed trick, every opmode should have this)
        //   normally every time we ask a sensor something, the hub answers one at a time.
        //   AUTO mode = the hub sends EVERYTHING at once, once per loop. way faster.
        //   "for (LynxModule hub : ...)" = do this for EACH hub on the robot
        //   (control hub, and the expansion hub if theres one)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // tell the indexer subsystem to find its motor and get ready.
        // we hand it hardwareMap (the robot's list of parts) so it can look for "indexer_motor"
        indexer.init(hardwareMap);
    }


    // ---------------------------------------------------------------------------------
    // loop()  -  runs OVER AND OVER after you press START (50+ times a second)
    // ---------------------------------------------------------------------------------
    @Override
    public void loop() {

        //BUTTONS
        // "gamepad1.dpad_up && !lastUp" reads as:
        //   gamepad1.dpad_up = is dpad up pressed RIGHT NOW?
        //   &&               = AND
        //   !lastUp          = was it NOT pressed last loop?  (! means NOT, it flips true/false)
        // both true = you JUST pressed it this exact loop. add 0.1 ONE time.
        // the next loop, lastUp is true, so holding it doesnt keep adding.
        //
        //   power += 0.1  is short for  power = power + 0.1   (add 0.1 to the box)
        //   power -= 0.1  is short for  power = power - 0.1   (take 0.1 away)
        if (gamepad1.dpad_up && !lastUp) power += 0.1;
        if (gamepad1.dpad_down && !lastDown) power -= 0.1;

        // save what the buttons are doing NOW, so NEXT loop knows what they were doing
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // keep power between 0 and 1. no matter how many times you press, it cant go past those.
        //   Math.min(1, power) = whichever is SMALLER: 1 or power.  so if power is 1.3 -> 1
        //   Math.max(0, ...)   = whichever is BIGGER: 0 or that.    so if power is -0.2 -> 0
        // power is never negative here. the triggers pick forward or backward instead.
        power = Math.max(0, Math.min(1, power));

        //INDEXER
        // triggers dont just say pressed/not pressed. they go from 0 (let go) to 1 (squeezed all the way).
        // "> 0.5" = squeezed more than halfway = counts as pressed.
        //
        // if / else if / else = check these in order, only the FIRST one thats true happens:
        if (gamepad1.right_trigger > 0.5) {
            // right trigger held -> forward at our power
            indexer.setPower(power);
        } else if (gamepad1.left_trigger > 0.5) {
            // left trigger held -> backward. the minus sign flips it: 0.5 becomes -0.5
            indexer.setPower(-power);
        } else {
            // neither trigger -> stop
            indexer.stop();
        }

        //SCREEN
        // how long one loop takes. if this gets big (like 50+ ms) the robot feels laggy.
        //   System.nanoTime() = the time right now, in nanoseconds (billionths of a second)
        //   now - lastLoopNs  = time since the last loop
        //   / 1e6             = divide by 1,000,000 to turn nanoseconds into milliseconds
        //   the first loop has nothing to compare to, so it just shows 0
        //   (lastLoopNs == 0 ? 0 : ...) = "is this the first loop? then 0, otherwise do the math"
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now; // save it for next loop

        // if the indexer subsystem couldnt find the motor, put a warning on the screen.
        //   ! = NOT.  so "!indexer.isConnected()" = "the indexer is NOT connected"
        //   the + signs glue words together into one sentence
        if (!indexer.isConnected()) telemetry.addLine("NO INDEXER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");

        // the lines that show on the driver hub screen.
        //   telemetry.addData("Label", ...) shows   Label : value
        //   "%.1f" = show the number with 1 decimal (0.5),  "%.0f" = no decimals (300)
        telemetry.addData("Power", "%.1f", power);                 // power a trigger WILL use
        telemetry.addData("Running", "%.1f", indexer.getPower());  // power its using RIGHT NOW (minus = backward, 0 = stopped)
        telemetry.addData("Actual RPM", "%.0f", indexer.getRpm()); // how fast its really spinning
        telemetry.addData("Loop ms", "%.1f", loopMs);              // how long one loop took

        // nothing above shows up until you call update(). it sends it all to the screen at once
        telemetry.update();
    }
    // end of loop(). now it goes right back to the top of loop() and does it all again


    // ---------------------------------------------------------------------------------
    // stop()  -  runs ONE time when you press STOP
    // ---------------------------------------------------------------------------------
    // always turn motors off here so nothing keeps spinning after the opmode ends
    @Override
    public void stop() {
        indexer.stop();
    }
}
// end of the whole TeleOp_IndexerTest
