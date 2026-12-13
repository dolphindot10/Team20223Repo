// #####################################################################################
// #                                                                                   #
// #   FLYWHEEL SUBSYSTEM                                                              #
// #   READ THIS SECOND, after IndexerSubsystem.java                                   #
// #   (any java word you forget is explained in PART 3 of IndexerSubsystem.java)      #
// #                                                                                   #
// #####################################################################################
//
// ======================================================================================
// PART 1: WHAT IS THE FLYWHEEL? (the robot part)
// ======================================================================================
//
//   the big wheel in the shooter. it spins REALLY fast.
//   the indexer pushes a ball into it -> the spinning wheel grabs the ball
//   -> the ball gets thrown at the hive.
//
//   one motor spins the wheel, through a belt.
//
// ======================================================================================
// PART 2: HOW IS THIS DIFFERENT FROM THE INDEXER?
// ======================================================================================
//
//   INDEXER  -> we tell it a POWER.   "push this hard"       (like pressing the gas pedal)
//   FLYWHEEL -> we tell it a SPEED.   "spin at exactly 3000" (like cruise control)
//
//   why does the flywheel need an exact speed?
//     same speed every shot = the ball flies the same way every shot.
//     if we used power instead, the wheel would spin slower when the battery gets low,
//     and shots would start falling short halfway through a match.
//
// ======================================================================================
// PART 3: NEW WORDS
// ======================================================================================
//
//   RPM    Rotations Per Minute = how many full spins in 1 minute.
//          3000 rpm = 3000 spins every minute = 50 spins every SECOND. thats fast.
//
//   TICKS  the encoder (a little sensor on the back of the motor) counts tiny clicks
//          as the motor turns. our motor counts 28 clicks ("ticks") per full turn.
//
//   ENCODER WIRE  the small extra cable from the motor to the hub (next to the power cable).
//          if its not plugged in, the motor cant measure its speed, so it cant hold a speed.
//
// ======================================================================================
// THE SHAPE IS THE SAME AS IndexerSubsystem:
//   package -> imports -> class starts -> boxes -> init() -> buttons -> class ends
// ======================================================================================


// the folder this file lives in (same as IndexerSubsystem, theyre in the same folder)
package org.firstinspires.ftc.teamcode.subsystems;


// ------------------------------------------------------------------------------------
// IMPORTS = borrowed tools
// ------------------------------------------------------------------------------------

// basic motor settings (FLOAT, RUN_USING_ENCODER, etc)
import com.qualcomm.robotcore.hardware.DcMotor;

// the fancy motor. this time we need its extra powers:
//   setVelocity = "hold this exact speed"
//   getVelocity = "how fast are you going right now?"
import com.qualcomm.robotcore.hardware.DcMotorEx;

// FORWARD and REVERSE
import com.qualcomm.robotcore.hardware.DcMotorSimple;

// the robots list of parts (the config)
import com.qualcomm.robotcore.hardware.HardwareMap;

// a holder for the 4 speed-control numbers (P, I, D, F). explained in init() step 4
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

// our numbers file
import org.firstinspires.ftc.teamcode.utils.Constants;


// ------------------------------------------------------------------------------------
// THE BLUEPRINT STARTS HERE. it ends at the very last } in the file
// ------------------------------------------------------------------------------------
public class FlywheelSubsystem {


    // ================================================================================
    // THE BOXES this remote remembers
    // ================================================================================

    // BOX 1: the motor.
    //   private = only this file can touch it
    //   starts EMPTY (null). init() puts the real motor in.
    private DcMotorEx motor;

    // BOX 2: the speed we last asked for (a sticky note to ourselves).
    //   setRpm() writes on it. getTargetRpm() reads it so the screen can show "Target RPM".
    //   starts at 0.
    private double targetRpm = 0;


    // ================================================================================
    // BUTTON: init()
    // when does it run?  ONE time, when you press INIT
    // what does it do?   finds the motor and sets it up for speed control
    // ================================================================================
    // (HardwareMap hwMap) = the opmode hands us the robots list of parts
    public void init(HardwareMap hwMap) {

        // STEP 1: look in the config for "flywheel_motor" and put it in the motor box.
        //   tryGet = if its not there, put null (empty) in the box instead of crashing
        motor = hwMap.tryGet(DcMotorEx.class, Constants.FLYWHEEL_MOTOR_NAME);

        // STEP 2: no motor found? leave now.
        //   the lines below all use the motor box. using an empty box = crash.
        if (motor == null) return;

        // STEP 3: which way is forward?
        //   (question) ? (if yes) : (if no)
        //   is FLYWHEEL_REVERSED true?  yes -> REVERSE,  no -> FORWARD
        // IF THE WHEEL SPINS THE WRONG WAY: set FLYWHEEL_REVERSED to true in Constants
        motor.setDirection(Constants.FLYWHEEL_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // STEP 4: turn on speed control (cruise control). two lines:
        //
        //   line 1: STOP_AND_RESET_ENCODER
        //           set the tick counter back to 0. like resetting a stopwatch.
        //
        //   line 2: RUN_USING_ENCODER
        //           "use the encoder to HOLD a speed".
        //           after this, when we say "go 1400 ticks per second", the hub keeps
        //           checking the real speed, about 20 times a second, all by itself:
        //             too slow? -> give it more power
        //             too fast? -> give it less power
        //           we dont have to write any of that. the hub does it.
        //
        // THIS ONLY WORKS IF THE ENCODER WIRE IS PLUGGED IN
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // STEP 5: tell the hub HOW to do the cruise control. 4 numbers: P, I, D, F.
        //
        //   think of you driving a car and trying to stay at exactly 60 mph:
        //
        //   F = "Feedforward". your first guess.
        //       "to go 60, i usually press the gas about THIS much"
        //       gets you close right away. the most important number.
        //
        //   P = "Proportional". fixing the mistake.
        //       "im at 55, thats 5 too slow, press a little harder"
        //       bigger P = fixes faster. TOO big = the speed wobbles up and down.
        //
        //   I and D = extra fixing tricks. we leave them at 0, we dont need them.
        //
        //   new PIDFCoefficients(P, I, D, F) = put the 4 numbers together in one holder
        //   setPIDFCoefficients(...)          = hand that holder to the motor
        //
        //   the numbers live in Constants: FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F
        //   IF "Actual RPM" NEVER GETS CLOSE TO "Target RPM", these need tuning
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                Constants.FLYWHEEL_P, Constants.FLYWHEEL_I, Constants.FLYWHEEL_D, Constants.FLYWHEEL_F));

        // STEP 6: what happens when power goes to 0?
        //
        //   FLOAT = coast. the wheel slowly spins down by itself (like a bike when you stop pedaling)
        //   BRAKE = (the other choice) stop instantly
        //
        //   the INDEXER uses BRAKE. the FLYWHEEL uses FLOAT. why different?
        //   the flywheel is heavy and spinning 50 times a second.
        //   stopping it instantly would yank the belt and the motor super hard.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }
    // ^ end of init()


    // ================================================================================
    // BUTTON: setRpm(rpm)
    // what does it do?  spins the WHEEL at the speed you hand it. 0 = stop
    // how to press it:  flywheel.setRpm(3000);    (then inside here, rpm is 3000)
    // ================================================================================
    public void setRpm(double rpm) {

        // write it on the sticky note, so the screen can show "Target RPM"
        targetRpm = rpm;

        // no motor? leave. nothing to spin
        if (motor == null) return;

        // asked for 0 (or less than 0)? just cut the power and leave.
        //   <= means "smaller than or equal to"
        //   power 0 + FLOAT (from init step 6) = the wheel coasts down by itself
        //   { } = when the if has MORE than one instruction, they go inside { }
        if (rpm <= 0) {
            motor.setPower(0);
            return; // leave here. dont do the math below
        }

        // the motor doesnt understand "rpm". it only understands "ticks per second".
        // so we translate in 2 steps:

        // TRANSLATE STEP 1: wheel speed -> motor speed
        //
        //   the belt might make the wheel spin a different speed than the motor
        //   (if the 2 pulleys are different sizes, like gears on a bike).
        //   FLYWHEEL_RATIO (in Constants) = how many times the WHEEL turns for 1 MOTOR turn.
        //     1.0 = same size pulleys = same speed           3000 / 1.0 = 3000
        //     2.0 = wheel spins twice as fast as the motor   3000 / 2.0 = 1500 (motor only needs half)
        //
        //   "double motorRpm = ..." = make a NEW box called motorRpm and put the answer in it.
        //   this box only exists inside this button. it disappears when the button is done.
        double motorRpm = rpm / Constants.FLYWHEEL_RATIO;

        // TRANSLATE STEP 2: motor rpm -> ticks per second
        //
        //   motorRpm * 28  = ticks every MINUTE  (28 ticks in each turn)
        //   / 60           = ticks every SECOND  (60 seconds in a minute)
        //
        //   EXAMPLE:  3000 * 28 = 84000 ticks a minute
        //             84000 / 60 = 1400 ticks a second
        //
        //   motor.setVelocity(1400) = "hold 1400 ticks per second". the cruise control does the rest.
        motor.setVelocity(motorRpm * Constants.FLYWHEEL_TICKS_PER_REV / 60.0);
    }


    // ================================================================================
    // BUTTON: stop()
    // what does it do?  stops the wheel (it coasts down slowly, thats normal)
    // how to press it:  flywheel.stop();
    // ================================================================================
    // just presses our own setRpm button with 0. easier to read in the opmode.
    public void stop() {
        setRpm(0);
    }


    // ================================================================================
    // BUTTON: getTargetRpm()
    // what does it do?  ANSWERS with the speed we ASKED for (reads the sticky note)
    // ================================================================================
    // double = answers with a number.   return targetRpm = hand back whats in that box
    public double getTargetRpm() {
        return targetRpm;
    }


    // ================================================================================
    // BUTTON: getRpm()
    // what does it do?  ANSWERS with how fast the wheel is REALLY spinning right now
    // how to press it:  flywheel.getRpm()
    // ================================================================================
    // its the exact same translating as setRpm, just BACKWARDS
    public double getRpm() {

        // no motor? answer 0 instead of crashing
        if (motor == null) return 0;

        // ticks per second -> motor rpm
        //   motor.getVelocity() = ticks per second right now      example: 1400
        //   / 28                = full turns per second            1400 / 28 = 50
        //   * 60                = full turns per minute (rpm)      50 * 60 = 3000
        double motorRpm = motor.getVelocity() / Constants.FLYWHEEL_TICKS_PER_REV * 60.0;

        // motor rpm -> wheel rpm (the belt again. this time TIMES instead of divide,
        // because were going the other direction)
        return motorRpm * Constants.FLYWHEEL_RATIO;
    }


    // ================================================================================
    // BUTTON: isConnected()
    // what does it do?  ANSWERS true or false: did we find the motor?
    // ================================================================================
    // motor != null = "is the motor box NOT empty?"   found it = true,  not in config = false
    public boolean isConnected() {
        return motor != null;
    }
}
// ^ end of the whole FlywheelSubsystem blueprint
