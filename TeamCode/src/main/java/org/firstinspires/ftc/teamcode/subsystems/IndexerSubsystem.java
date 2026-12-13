// =====================================================================================
// INDEXER SUBSYSTEM  (read this file FIRST, its the easiest one)
// =====================================================================================
//
// WHAT IS THE INDEXER?
//   on the robot theres one motor. a belt goes from that motor to two wheels.
//   when the motor spins, the belt spins both wheels, and the wheels push balls
//   up toward the shooter.
//
// WHAT IS A "SUBSYSTEM"?
//   a subsystem is a file that controls ONE part of the robot.
//   this file is the ONLY file allowed to touch the indexer motor.
//   other files (the opmodes) just ask this file nicely:
//       "hey indexer, spin at half power"      -> indexer.setPower(0.5)
//       "hey indexer, stop"                    -> indexer.stop()
//   think of it like a tv remote. the opmode presses buttons on the remote,
//   and this file is the remote's insides that actually talk to the tv (the motor).
//
// WHAT IS "POWER"?
//   power is how hard the motor pushes. its a number from -1 to 1.
//       1    = full speed forward
//       0.5  = half speed forward
//       0    = off
//      -0.5  = half speed BACKWARD
//      -1    = full speed backward
//
// HOW TO READ JAVA COMMENTS
//   anything after two slashes  //  is a comment. the robot ignores it.
//   comments are only for humans to read. thats what youre reading right now.
// =====================================================================================


// "package" = which folder this file lives in.
// its like the file's home address. java needs it to find the file.
// the folder is: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems
// (the dots in the name are the slashes between folders)
package org.firstinspires.ftc.teamcode.subsystems;

// "import" = borrow a tool that someone else already made.
// we didnt write any of these, FIRST (the people who made the ftc robot code) did.
// without these lines java would say "what is a DcMotor? never heard of it"

// DcMotor = the basic motor tool. we borrow it for the settings like BRAKE
import com.qualcomm.robotcore.hardware.DcMotor;
// DcMotorEx = a fancier motor tool ("Ex" = extra). it can also tell us how fast its spinning
import com.qualcomm.robotcore.hardware.DcMotorEx;
// DcMotorSimple = where FORWARD and REVERSE live (which way the motor spins)
import com.qualcomm.robotcore.hardware.DcMotorSimple;
// HardwareMap = the list of everything plugged into the robot, with their names.
// its the "config" you make on the driver hub
import com.qualcomm.robotcore.hardware.HardwareMap;

// Constants = OUR file with all our numbers in it (utils/Constants.java)
// we keep numbers there so you only change them in one place
import org.firstinspires.ftc.teamcode.utils.Constants;


// "public class IndexerSubsystem" = here starts the IndexerSubsystem.
//   class  = a blueprint. like a recipe. everything between the { and the matching }
//            at the very bottom of the file is part of this recipe
//   public = other files are allowed to use it
public class IndexerSubsystem {

    // ---------------------------------------------------------------------------------
    // VARIABLES (the things this file remembers)
    // a variable is a box with a name that holds something.
    // ---------------------------------------------------------------------------------

    // this box holds the motor.
    //   private   = only THIS file can open this box. other files cant touch the motor directly
    //   DcMotorEx = what kind of thing goes in the box (a motor)
    //   motor     = the name of the box
    //
    // at the start the box is EMPTY. java calls an empty box "null".
    // init() (below) puts the real motor in the box.
    // if the motor isnt in the config, the box stays null (empty).
    private DcMotorEx motor;

    // YOUR QUESTION: "the power we last asked for, so the opmode can show it" ??
    //
    // this is a box called "power" that holds ONE number.
    //   double = the box holds a number that can have decimals, like 0.5 or -0.75
    //   = 0    = when the robot starts, put 0 in the box (0 = off)
    //
    // why do we need it? like writing a note to yourself.
    //   1. the opmode says indexer.setPower(0.5)
    //   2. setPower (further down) writes 0.5 in this box AND tells the motor 0.5
    //   3. later the opmode wants to put it on the screen, so it asks indexer.getPower()
    //   4. getPower just reads the note: "0.5"
    // without this box, the screen would have no way to know what power we picked.
    private double power = 0;


    // ---------------------------------------------------------------------------------
    // init()  -  runs ONE time, when you press INIT on the driver hub
    // ---------------------------------------------------------------------------------
    // "public void init(HardwareMap hwMap)"
    //   public     = other files (the opmode) can call this
    //   void       = it doesnt give anything back, it just does stuff
    //   init       = the name. short for "initialize" = "get ready"
    //   (HardwareMap hwMap) = the opmode hands us the robot's list of parts.
    //                         inside this method we call that list "hwMap"
    public void init(HardwareMap hwMap) {

        // look in the config for a motor named "indexer_motor" (the name is in Constants)
        // and put it in our motor box.
        //   tryGet = "try to get it". if its not there, give back null (empty) instead of crashing.
        //            (the other way, get, would CRASH the whole opmode if the name is missing)
        //   DcMotorEx.class = "im looking for a motor"
        motor = hwMap.tryGet(DcMotorEx.class, Constants.INDEXER_MOTOR_NAME);

        // YOUR QUESTION: what does return mean?
        //
        // return = "STOP this method right now. skip everything below and leave."
        // its like reading a recipe that says "if you have no eggs, stop here."
        //
        // "if (motor == null) return;" reads:
        //   if   the motor box  is equal to  empty,   stop here.
        //   ==  = "is it equal to?"  (TWO equal signs = asking a question.
        //          ONE equal sign = putting something in a box, like motor = ...)
        //   null = empty
        //
        // why? if theres no motor, the lines below would try to set up a motor
        // that doesnt exist, and the robot would crash. so we leave early instead.
        // if the motor IS there, the if is false, return doesnt happen, and we keep going.
        if (motor == null) return;

        // YOUR QUESTION: what does the "?" and the ":" mean?
        //
        // its a short way to write an if/else that picks between 2 things:
        //     (question)  ?  (pick this if YES)  :  (pick this if NO)
        //
        // so this line reads:
        //     is INDEXER_REVERSED true?
        //         ? yes -> use REVERSE
        //         : no  -> use FORWARD
        //
        // its the exact same as writing this longer version:
        //     if (Constants.INDEXER_REVERSED) {
        //         motor.setDirection(DcMotorSimple.Direction.REVERSE);
        //     } else {
        //         motor.setDirection(DcMotorSimple.Direction.FORWARD);
        //     }
        //
        // what it does: decides which way counts as "forward" for this motor.
        // if balls go the wrong way on the robot, change INDEXER_REVERSED in Constants
        // to true. dont change it here.
        motor.setDirection(Constants.INDEXER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // RUN_WITHOUT_ENCODER = "just use the power i give you, dont try to hold a speed".
        // the encoder (the part on the motor that counts how far it turned)
        // still counts though, so we can still show the speed on the screen.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // what the motor does when power is 0:
        //   BRAKE = stop RIGHT AWAY, like slamming on the brakes
        //   FLOAT = (the other choice) roll to a stop slowly, like a bike when you stop pedaling
        // we want BRAKE so balls dont keep rolling into the shooter after we let go
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
    // the } above means the end of init()


    // ---------------------------------------------------------------------------------
    // setPower()  -  spin the motor at this power
    // ---------------------------------------------------------------------------------
    // the opmode calls this like:   indexer.setPower(0.5);
    // then inside here, "p" is 0.5.
    // (p is just a short name for "the power you asked for")
    public void setPower(double p) {

        // write it in our power box (the note to ourselves), so getPower() can read it later
        power = p;

        // "!=" means "is NOT equal to". so this reads:
        //   if the motor box is NOT empty, tell the motor to spin at power p.
        // if the box IS empty (no motor), we skip it, so nothing crashes.
        if (motor != null) motor.setPower(p);
    }


    // ---------------------------------------------------------------------------------
    // stop()  -  turn it off
    // ---------------------------------------------------------------------------------
    // this just calls setPower with 0. power 0 + BRAKE = stops right away.
    // we made a separate stop() so the opmode can just say indexer.stop(),
    // which is easier to read than indexer.setPower(0).
    public void stop() {
        setPower(0);
    }


    // ---------------------------------------------------------------------------------
    // getPower()  -  tell the opmode what power we last asked for
    // ---------------------------------------------------------------------------------
    // "public double getPower()"
    //   double = this time its NOT void. it gives back a number (a double)
    //   return power = hand back whatever number is in the power box
    //   (here return means "leave AND hand this back")
    // the opmode uses it like:  telemetry.addData("Running", indexer.getPower());
    public double getPower() {
        return power;
    }


    // ---------------------------------------------------------------------------------
    // getRpm()  -  how fast is it REALLY spinning right now?
    // ---------------------------------------------------------------------------------
    // RPM = rotations per minute = how many full spins in one minute.
    //
    // HOW THE MATH WORKS
    //   the encoder counts little clicks called "ticks" as the motor turns.
    //   getVelocity() tells us how many ticks happen every SECOND.
    //   INDEXER_TICKS_PER_REV = how many ticks make ONE full turn (28 for our bare 6000 rpm gobilda)
    //
    //   step 1:  ticks per second / ticks per turn  = turns per second
    //   step 2:  turns per second x 60              = turns per minute (rpm)
    //
    //   example: getVelocity() says 1400 ticks per second
    //            1400 / 28 = 50 turns per second
    //            50 x 60   = 3000 rpm
    //
    // if INDEXER_TICKS_PER_REV doesnt match the real motor, this number is wrong.
    // the motor still works fine, only the screen is wrong.
    public double getRpm() {
        // no motor = hand back 0 instead of crashing
        if (motor == null) return 0;

        // the "/" means divide and the "*" means times
        return motor.getVelocity() / Constants.INDEXER_TICKS_PER_REV * 60.0;
    }


    // ---------------------------------------------------------------------------------
    // isConnected()  -  did we find the motor?
    // ---------------------------------------------------------------------------------
    // boolean = a true or false answer (yes or no)
    //   motor != null  is a question: "is the motor box NOT empty?"
    //     motor found     -> true
    //     motor not found -> false
    // the opmode uses this to put a warning on the screen like
    // "NO INDEXER MOTOR: add indexer_motor to the config"
    public boolean isConnected() {
        return motor != null;
    }
}
// the } above is the end of the whole IndexerSubsystem class (matches the { at the top)
