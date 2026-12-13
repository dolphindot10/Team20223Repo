// =====================================================================================
// FLYWHEEL SUBSYSTEM  (read this SECOND, after IndexerSubsystem)
// =====================================================================================
//
// WHAT IS THE FLYWHEEL?
//   the big wheel in the shooter. it spins super fast. the indexer pushes a ball into it,
//   the spinning wheel grabs the ball and throws it at the hive.
//   one motor spins the wheel through a belt.
//
// WHY IS THIS DIFFERENT FROM THE INDEXER?
//   the indexer just gets a POWER ("push this hard").
//   the flywheel gets a SPEED ("spin at exactly 3000 rpm").
//   speed matters for shooting: same speed every time = the ball flies the same every time.
//   if we used power, the speed would drop when the battery gets low and shots would fall short.
//
// WORDS YOU NEED
//   rpm   = rotations per minute = how many full spins in 1 minute.
//           3000 rpm = the wheel spins around 3000 times every minute (50 times a SECOND)
//   ticks = the encoder (a sensor on the back of the motor) counts tiny clicks as it turns.
//           the 6000 rpm gobilda motor counts 28 ticks for every 1 full turn.
//
// THIS FILE HAS THE SAME SHAPE AS IndexerSubsystem
//   variables at the top, init(), then small methods. if something here looks
//   familiar, its explained in more detail in IndexerSubsystem.java
// =====================================================================================


// which folder this file lives in (its "home address")
package org.firstinspires.ftc.teamcode.subsystems;

// borrowed tools (someone else made these, we just use them)
import com.qualcomm.robotcore.hardware.DcMotor;           // basic motor settings (FLOAT, modes)
import com.qualcomm.robotcore.hardware.DcMotorEx;         // fancy motor that can hold a speed
import com.qualcomm.robotcore.hardware.DcMotorSimple;     // FORWARD and REVERSE
import com.qualcomm.robotcore.hardware.HardwareMap;       // the robot's list of parts (the config)
import com.qualcomm.robotcore.hardware.PIDFCoefficients;  // the 4 numbers that control speed (see init)

// our own numbers file (utils/Constants.java)
import org.firstinspires.ftc.teamcode.utils.Constants;


// the start of the FlywheelSubsystem recipe. everything until the last } belongs to it
public class FlywheelSubsystem {

    // ---------------------------------------------------------------------------------
    // VARIABLES (boxes this file remembers stuff in)
    // ---------------------------------------------------------------------------------

    // the box for the motor. starts empty (null). init() fills it.
    // private = only this file can touch the motor
    private DcMotorEx motor;

    // the speed we last asked for, so the screen can show "Target RPM"
    // double = a number with decimals allowed
    private double targetRpm = 0;


    // ---------------------------------------------------------------------------------
    // init()  -  runs ONE time when you press INIT. finds the motor and sets it up
    // ---------------------------------------------------------------------------------
    // void = gives nothing back.  hwMap = the robot's list of parts, handed to us by the opmode
    public void init(HardwareMap hwMap) {

        // find the motor named "flywheel_motor" in the config and put it in the box.
        // tryGet = if its not in the config, give null (empty) instead of crashing
        motor = hwMap.tryGet(DcMotorEx.class, Constants.FLYWHEEL_MOTOR_NAME);

        // no motor found? stop here. setting up a motor that doesnt exist would crash.
        // == means "is it equal to?",  null means empty,  return means "stop and go back"
        if (motor == null) return;

        // which way is forward.  (question) ? (if yes) : (if no)
        // if the wheel spins the wrong way, change FLYWHEEL_REVERSED in Constants to true
        motor.setDirection(Constants.FLYWHEEL_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // two steps to turn on speed control:
        //   1. STOP_AND_RESET_ENCODER = set the tick counter back to 0 (like a stopwatch reset)
        //   2. RUN_USING_ENCODER      = "use the encoder to HOLD a speed"
        //      now when we say "spin at 1400 ticks per second", the hub keeps checking
        //      the real speed and adds or takes away power to stay there. all by itself.
        // this ONLY works if the encoder wire (the small extra cable) is plugged into the hub
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // PIDF = 4 numbers that tell the hub HOW to hold the speed.
        // think of it like cruise control in a car:
        //   F (feedforward) = "for this speed, press the gas about THIS much to start"
        //                     the biggest one. gets you close right away
        //   P (proportional)= "if youre too slow, press harder. too fast, let off"
        //                     bigger P = fixes faster, but too big = speed wobbles up and down
        //   I and D         = extra fixes. we leave them at 0, we dont need them
        // the numbers live in Constants (FLYWHEEL_P, _I, _D, _F).
        // if "Actual RPM" never gets close to "Target RPM", these need tuning
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                Constants.FLYWHEEL_P, Constants.FLYWHEEL_I, Constants.FLYWHEEL_D, Constants.FLYWHEEL_F));

        // what happens at power 0:
        //   FLOAT = coast. the wheel slowly spins down by itself (like a bike when you stop pedaling)
        //   BRAKE = (the other choice) stop instantly
        // we use FLOAT. stopping a heavy wheel spinning 3000 rpm instantly would yank
        // the belt and the motor really hard
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }


    // ---------------------------------------------------------------------------------
    // setRpm()  -  spin the WHEEL at this speed. 0 = stop
    // ---------------------------------------------------------------------------------
    // the opmode calls it like:  flywheel.setRpm(3000);   then inside here, rpm is 3000
    public void setRpm(double rpm) {

        // remember it for the screen
        targetRpm = rpm;

        // no motor = nothing to do. stop here so nothing crashes
        if (motor == null) return;

        // asked for 0 (or less)? just cut the power.
        // power 0 + FLOAT (from init) = the wheel coasts down by itself.
        // <= means "less than or equal to"
        if (rpm <= 0) {
            motor.setPower(0);
            return; // stop here, dont do the math below
        }

        // the motor doesnt understand "rpm". it only understands "ticks per second".
        // so we convert in 2 steps.

        // STEP 1: wheel speed -> motor speed
        //   the belt might make the wheel spin faster or slower than the motor
        //   (if the pulleys are different sizes).
        //   FLYWHEEL_RATIO = how many times the WHEEL turns for 1 MOTOR turn.
        //     ratio 1.0 = same size pulleys = wheel and motor spin the same speed
        //     ratio 2.0 = wheel spins twice as fast, so the motor only needs half
        //   example with ratio 1.0:  3000 / 1.0 = 3000 motor rpm
        double motorRpm = rpm / Constants.FLYWHEEL_RATIO;

        // STEP 2: motor rpm -> ticks per second
        //   rpm x 28 ticks per turn = ticks per MINUTE
        //   divide by 60            = ticks per SECOND (60 seconds in a minute)
        //   example: 3000 x 28 / 60 = 1400 ticks per second
        // setVelocity = "hold this speed". the hub does the rest using the PIDF numbers
        motor.setVelocity(motorRpm * Constants.FLYWHEEL_TICKS_PER_REV / 60.0);
    }


    // ---------------------------------------------------------------------------------
    // stop()  -  stop the wheel (it coasts down)
    // ---------------------------------------------------------------------------------
    // just calls setRpm(0). nicer to read in the opmode: flywheel.stop()
    public void stop() {
        setRpm(0);
    }


    // ---------------------------------------------------------------------------------
    // getTargetRpm()  -  the speed we ASKED for
    // ---------------------------------------------------------------------------------
    // double = gives back a number.  return = hand it back
    public double getTargetRpm() {
        return targetRpm;
    }


    // ---------------------------------------------------------------------------------
    // getRpm()  -  how fast the wheel is REALLY spinning right now
    // ---------------------------------------------------------------------------------
    // the exact same math as setRpm, just backwards
    public double getRpm() {
        // no motor = say 0 instead of crashing
        if (motor == null) return 0;

        // getVelocity() = how many ticks per second the encoder is counting right now.
        // ticks per second / 28 ticks per turn = turns per second
        // turns per second x 60                = turns per minute (rpm)
        // example: 1400 / 28 x 60 = 3000 motor rpm
        double motorRpm = motor.getVelocity() / Constants.FLYWHEEL_TICKS_PER_REV * 60.0;

        // motor speed -> wheel speed (the belt ratio again, this time times instead of divide)
        return motorRpm * Constants.FLYWHEEL_RATIO;
    }


    // ---------------------------------------------------------------------------------
    // isConnected()  -  did we find the motor?
    // ---------------------------------------------------------------------------------
    // boolean = true or false.  != means "is NOT equal to"
    // motor box not empty = true (found it).  empty = false (not in the config)
    public boolean isConnected() {
        return motor != null;
    }
}
// end of the FlywheelSubsystem recipe
