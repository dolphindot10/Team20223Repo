// #####################################################################################
// #                                                                                   #
// #   INDEXER SUBSYSTEM                                                               #
// #   READ THIS FILE FIRST. it is the easiest one, and it explains every java word    #
// #   that the other 3 files use.                                                     #
// #                                                                                   #
// #####################################################################################
//
// ======================================================================================
// PART 1: WHAT IS THE INDEXER? (the robot part)
// ======================================================================================
//
//   on the robot there is ONE motor.
//   a belt (like a bike chain, but rubber) goes from that motor to two wheels.
//   when the motor spins -> the belt moves -> both wheels spin -> the wheels push
//   the balls up into the shooter.
//
//   so to control the indexer, we only have to control ONE motor. thats it.
//
// ======================================================================================
// PART 2: WHAT IS THIS FILE? (a "subsystem")
// ======================================================================================
//
//   this file is like a TV REMOTE for the indexer.
//
//     - the remote has buttons:   setPower, stop, getPower, getRpm, isConnected
//     - other files (the opmodes) press those buttons, like:  indexer.stop()
//     - the remote's insides (the code in this file) talk to the actual motor
//
//   why bother? so ONLY this file ever touches the indexer motor.
//   if the indexer acts weird, you only have to look in ONE file: this one.
//
// ======================================================================================
// PART 3: JAVA WORDS YOU NEED (come back here any time you forget one)
// ======================================================================================
//
//   COMMENT    anything after  //  is a comment. the robot SKIPS it completely.
//              comments are notes for humans. like this one.
//
//   VARIABLE   a BOX with a name on it. the box holds one thing.
//                 double power = 0;
//                 ^^^^^^ ^^^^^   ^
//                 what   name    what goes in the box at the start
//                 kind
//              you can change whats in the box later:   power = 0.5;
//              ONE equal sign  =  means "put this in the box". its NOT a question.
//
//   KINDS OF BOXES
//     double   holds a number that can have decimals:   0.5   -1   3000.25
//     boolean  holds only true or false (yes or no)
//     DcMotorEx   holds a motor
//
//   null       an EMPTY box. nothing in it.
//              if you try to use whats in an empty box, the robot CRASHES.
//              so before using a box that might be empty, we check:  if (motor != null)
//
//   METHOD     a NAMED LIST OF INSTRUCTIONS, saved for later.
//                 public void stop() {
//                     setPower(0);
//                 }
//              - stop is the NAME
//              - everything between the { and the } is the LIST OF INSTRUCTIONS
//              - writing it down does NOT run it. it just saves it.
//              - it only runs when someone CALLS it:   indexer.stop();
//              its like writing a recipe. the food only gets made when someone uses the recipe.
//
//   ( ) after a method name = the stuff you hand to it.
//              setPower(0.5)  = "run setPower, and here, take 0.5"
//              stop()         = "run stop". empty ( ) = you dont hand it anything
//
//   void       the method does stuff but doesnt hand anything back.
//              (stop() just stops the motor. it doesnt answer you)
//
//   return     two meanings, both mean "leave the method now":
//                return;        = stop here, leave, skip everything below
//                return power;  = leave, AND hand back whats in the power box
//                                 (like answering a question)
//
//   CLASS      a BLUEPRINT. this whole file is the blueprint for "an indexer remote".
//              the blueprint isnt a real remote. the opmode builds a real one from it with:
//                 new IndexerSubsystem()
//
//   public     anyone (any other file) can use it
//   private    ONLY this file can use it. other files cant even see it
//
//   if         "only do this IF something is true"
//                 if (motor == null) return;
//                 = if the motor box is empty, leave
//
//   QUESTIONS (they answer true or false)
//     ==   is it equal to?          (TWO equal signs = question. ONE = put in the box!)
//     !=   is it NOT equal to?
//     >    is it bigger than?
//     <=   is it smaller than or equal to?
//
//   ;          the period at the end of every instruction. forget it = red error
//
//   .          "the thing on the right belongs to the thing on the left"
//                 motor.setPower(0.5)   = the motor's setPower button
//                 Constants.INDEXER_MOTOR_NAME  = the INDEXER_MOTOR_NAME inside Constants
//
// ======================================================================================
// PART 4: WHAT IS "POWER"?
// ======================================================================================
//
//   power = how hard the motor pushes. a number from -1 to 1.
//      1    = full speed forward
//      0.5  = half speed forward
//      0    = off
//     -0.5  = half speed BACKWARD   (the minus sign means backward)
//     -1    = full speed backward
//
// ======================================================================================
// NOW THE ACTUAL CODE STARTS
// ======================================================================================


// ------------------------------------------------------------------------------------
// PACKAGE = the folder this file lives in
// ------------------------------------------------------------------------------------
// its the file's home address. java uses it to find this file.
// the dots are like the slashes between folders:
//   org/firstinspires/ftc/teamcode/subsystems
// every file in the subsystems folder starts with this exact line.
package org.firstinspires.ftc.teamcode.subsystems;


// ------------------------------------------------------------------------------------
// IMPORTS = borrowing tools that someone else already made
// ------------------------------------------------------------------------------------
// we didnt write motors from scratch. FIRST (the people who run ftc) did.
// "import" means "let me use your tool in this file".
// without these lines, java would say "DcMotor?? never heard of it" and give a red error.

// DcMotor = the basic motor tool. we need it for the settings like BRAKE and RUN_WITHOUT_ENCODER
import com.qualcomm.robotcore.hardware.DcMotor;

// DcMotorEx = a fancier motor tool. "Ex" means "extra".
// the extra part we need: it can tell us how fast the motor is spinning (getVelocity)
import com.qualcomm.robotcore.hardware.DcMotorEx;

// DcMotorSimple = where the words FORWARD and REVERSE live
import com.qualcomm.robotcore.hardware.DcMotorSimple;

// HardwareMap = the LIST of everything plugged into the robot, with its name.
// this is the "configuration" you set up on the driver hub.
// example: port 0 = "indexer_motor"
import com.qualcomm.robotcore.hardware.HardwareMap;

// Constants = OUR file of numbers and names (utils/Constants.java).
// we put numbers there so if one needs changing, you change it in ONE place
import org.firstinspires.ftc.teamcode.utils.Constants;


// ------------------------------------------------------------------------------------
// THE CLASS (the blueprint) STARTS HERE
// ------------------------------------------------------------------------------------
// "public class IndexerSubsystem {"
//   public           = other files are allowed to use this blueprint
//   class            = this is a blueprint
//   IndexerSubsystem = the blueprints name (must match the file name exactly)
//   {                = the blueprint starts here. it ends at the matching } at the very bottom
public class IndexerSubsystem {


    // ================================================================================
    // THE BOXES (variables) this remote remembers
    // ================================================================================

    // BOX 1: the motor
    //
    //   private   = only this file can touch this box.
    //               the opmode CANT do  indexer.motor.setPower(...)  directly.
    //               it HAS to use our buttons (setPower, stop). thats the whole point.
    //   DcMotorEx = this box holds a motor
    //   motor     = the boxs name
    //
    //   notice there is no  = something  at the end.
    //   that means the box starts EMPTY (null).
    //   init() (further down) is what puts the real motor in the box.
    private DcMotorEx motor;

    // BOX 2: the last power we asked for
    //
    //   double = this box holds a number with decimals
    //   power  = the boxs name
    //   = 0    = put 0 in it to start (0 = off)
    //
    //   WHY WE NEED THIS BOX: its a sticky note we write to ourselves.
    //     1. the opmode presses our button:   indexer.setPower(0.5)
    //     2. setPower writes 0.5 on the sticky note (this box) AND tells the motor 0.5
    //     3. later the opmode wants to show the power on the screen. it asks:  indexer.getPower()
    //     4. getPower reads the sticky note and answers: 0.5
    //   without this box, the screen would have no way to know what power we picked.
    private double power = 0;


    // ================================================================================
    // BUTTON: init()
    // when does it run?  ONE time, when you press INIT on the driver hub
    // what does it do?   finds the motor and sets it up
    // ================================================================================
    //
    // "public void init(HardwareMap hwMap) {"
    //   public  = other files (the opmode) can press this button
    //   void    = it does stuff, but doesnt hand anything back
    //   init    = the name. short for "initialize" = "get ready"
    //   (HardwareMap hwMap) = when the opmode presses this button, it has to hand us
    //                         the robots list of parts. inside here we call that list "hwMap".
    //                         (the opmode does:  indexer.init(hardwareMap);  )
    public void init(HardwareMap hwMap) {

        // STEP 1: find the motor and put it in our motor box
        //
        // read it right to left:
        //   Constants.INDEXER_MOTOR_NAME = the name "indexer_motor" (written in Constants)
        //   hwMap.tryGet(...)            = look through the robots list of parts for that name
        //   DcMotorEx.class              = "and its a motor im looking for"
        //   motor =                      = put whatever we found in the motor box
        //
        // tryGet = TRY to get it.
        //   found it     -> the motor goes in the box
        //   didnt find it -> null (empty) goes in the box. NO crash.
        //   (theres also hwMap.get(...) which CRASHES the whole opmode if the name is missing.
        //    we use tryGet so a missing motor just shows a warning instead)
        motor = hwMap.tryGet(DcMotorEx.class, Constants.INDEXER_MOTOR_NAME);

        // STEP 2: if theres no motor, leave now
        //
        //   if (motor == null)  = IF the motor box is empty (no motor was found)
        //   return;             = leave this method right now. skip everything below.
        //
        // why? the next lines all do  motor.something(...)
        //   doing  motor.something  on an EMPTY box = CRASH.
        //   so if its empty, we leave before we get there.
        // if the motor WAS found, the if is false, we DONT leave, and we keep going to step 3.
        if (motor == null) return;

        // STEP 3: which way is "forward"?
        //
        // motors can be mounted either way, so sometimes "forward" spins the wrong way.
        // INDEXER_REVERSED (in Constants) is true or false.
        //
        // the  ?  and  :  are a short way to pick between 2 things:
        //     (question)  ?  (pick this if YES)  :  (pick this if NO)
        //
        // so this reads:  is INDEXER_REVERSED true?
        //                    YES -> REVERSE
        //                    NO  -> FORWARD
        // and whichever one gets picked goes into  motor.setDirection(...)
        //
        // its the EXACT same as this longer way:
        //     if (Constants.INDEXER_REVERSED) {
        //         motor.setDirection(DcMotorSimple.Direction.REVERSE);
        //     } else {
        //         motor.setDirection(DcMotorSimple.Direction.FORWARD);
        //     }
        //
        // IF BALLS GO THE WRONG WAY ON THE ROBOT: change INDEXER_REVERSED in Constants.
        // dont change this line.
        motor.setDirection(Constants.INDEXER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // STEP 4: plain power mode
        //
        // RUN_WITHOUT_ENCODER = "just push as hard as i say. dont try to hold an exact speed"
        //
        // (the encoder is a little sensor on the back of the motor that counts how far it turned.
        //  "without encoder" sounds like its turned off, but its NOT. it still counts.
        //  so we can still show the speed on the screen. we just dont use it to control the motor)
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // STEP 5: what happens when the power goes to 0?
        //
        //   BRAKE = stop RIGHT AWAY. like slamming the brakes on a bike.
        //   FLOAT = (the other choice) roll to a stop slowly. like when you stop pedaling.
        //
        // we pick BRAKE, so when you let go of the trigger, balls stop moving right away
        // instead of rolling into the shooter by themselves
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
    // ^ that } is the end of init()


    // ================================================================================
    // BUTTON: setPower(p)
    // what does it do?  spins the motor at the power you hand it
    // how to press it:  indexer.setPower(0.5);
    // ================================================================================
    //
    // "public void setPower(double p) {"
    //   (double p) = you have to hand it a number. inside here, that number is called p.
    //                so if the opmode does  indexer.setPower(0.5);  then p is 0.5
    //                (p is just a short name. it stands for "power")
    public void setPower(double p) {

        // write it on our sticky note (the power box) so getPower() can read it later
        //   power = p;   means "put p in the power box"
        power = p;

        // tell the actual motor to spin at power p, BUT only if we have a motor
        //   if (motor != null)  = if the motor box is NOT empty
        //   motor.setPower(p)   = the motors own setPower button (made by FIRST)
        // if the box is empty, we skip it, so nothing crashes
        if (motor != null) motor.setPower(p);
    }


    // ================================================================================
    // BUTTON: stop()
    // what does it do?  turns the motor off (it brakes, because of step 5 in init)
    // how to press it:  indexer.stop();
    // ================================================================================
    //
    // all it does is press our OWN setPower button with 0.
    // why have it at all? because  indexer.stop()  is easier to read than  indexer.setPower(0)
    public void stop() {
        setPower(0);
    }


    // ================================================================================
    // BUTTON: getPower()
    // what does it do?  ANSWERS with the power we last asked for (reads the sticky note)
    // how to press it:  indexer.getPower()      (the opmode puts it on the screen)
    // ================================================================================
    //
    // "public double getPower() {"
    //   double (instead of void) = this button ANSWERS with a number
    //   return power;            = leave, and hand back whats in the power box
    public double getPower() {
        return power;
    }


    // ================================================================================
    // BUTTON: getRpm()
    // what does it do?  ANSWERS with how fast the motor is REALLY spinning right now
    // how to press it:  indexer.getRpm()
    // ================================================================================
    //
    // RPM = Rotations Per Minute = how many full spins in 1 minute.
    //
    // HOW THE MATH WORKS, SLOWLY:
    //   the encoder counts tiny clicks called "ticks" as the motor turns.
    //   our motor (bare 6000 rpm gobilda) counts 28 ticks for every 1 full turn.
    //
    //   motor.getVelocity()   = how many ticks happened in the last SECOND
    //   / INDEXER_TICKS_PER_REV (28)  = how many full TURNS that is, per second
    //   * 60                  = how many turns per MINUTE (60 seconds in a minute)
    //
    //   EXAMPLE:
    //     getVelocity() says 1400 ticks every second
    //     1400 / 28 = 50 full turns every second
    //     50 * 60   = 3000 turns every minute  =  3000 rpm
    //
    //   ( / means divide.  * means times. )
    public double getRpm() {

        // no motor? answer 0 instead of crashing
        if (motor == null) return 0;

        // do the math above and answer with it
        return motor.getVelocity() / Constants.INDEXER_TICKS_PER_REV * 60.0;
    }


    // ================================================================================
    // BUTTON: isConnected()
    // what does it do?  ANSWERS true or false: did we find the motor?
    // how to press it:  indexer.isConnected()
    // ================================================================================
    //
    // "public boolean isConnected() {"
    //   boolean = this button answers true or false
    //
    // "return motor != null;"
    //   motor != null  is a question: "is the motor box NOT empty?"
    //     we found the motor     -> box not empty -> answer true
    //     motor not in config    -> box empty     -> answer false
    //
    // the opmode uses this to show a warning on the driver hub:
    //   "NO INDEXER MOTOR: add indexer_motor to the config"
    public boolean isConnected() {
        return motor != null;
    }
}
// ^ that } is the end of the whole IndexerSubsystem blueprint (it matches the { up top)
