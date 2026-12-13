package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.utils.Constants;

// WHAT THIS IS
// the new robot's shooter. one motor spins the flywheel through a belt
// opmodes say "spin at 3000 rpm" and this file does the motor math
//
// ticks = the motor's encoder counts little clicks as it turns
// the 6000 rpm gobilda counts 28 ticks for every full turn of the motor
public class FlywheelSubsystem {

    // DcMotorEx = a motor that can also hold a speed and read its speed
    // null = nothing found in the config with that name
    private DcMotorEx motor;

    // the speed we last asked for, so the opmode can show it
    private double targetRpm = 0;

    // runs once at INIT. finds the motor and sets it up
    public void init(HardwareMap hwMap) {
        // tryGet gives null instead of crashing if the name isnt in the config
        motor = hwMap.tryGet(DcMotorEx.class, Constants.FLYWHEEL_MOTOR_NAME);
        if (motor == null) return; // no motor, nothing to set up

        // which way counts as forward. flip FLYWHEEL_REVERSED in Constants if it spins backwards
        motor.setDirection(Constants.FLYWHEEL_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // reset the tick count to 0, then turn on speed control
        // speed control only works with the encoder wire plugged in
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // PIDF = the numbers the hub uses to hold the speed
        // F = how much power to start with for a speed, P = how hard to fix it when its off
        // tune these if the actual rpm doesnt get close to the target
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                Constants.FLYWHEEL_P, Constants.FLYWHEEL_I, Constants.FLYWHEEL_D, Constants.FLYWHEEL_F));

        // FLOAT = when we stop, let the wheel spin down by itself
        // braking a heavy fast wheel would slam the motor and belt
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // spin the WHEEL at this rpm. 0 = stop
    public void setRpm(double rpm) {
        targetRpm = rpm;
        if (motor == null) return; // no motor, cant do anything

        if (rpm <= 0) {
            motor.setPower(0); // power 0 + FLOAT = coast down
            return;
        }

        // step 1: wheel rpm -> motor rpm
        // the belt can make the wheel spin faster or slower than the motor
        // FLYWHEEL_RATIO = wheel turns per 1 motor turn (1.0 = same speed)
        double motorRpm = rpm / Constants.FLYWHEEL_RATIO;

        // step 2: motor rpm -> ticks per second, the unit setVelocity wants
        // example: 3000 rpm x 28 ticks per turn / 60 seconds = 1400 ticks per second
        motor.setVelocity(motorRpm * Constants.FLYWHEEL_TICKS_PER_REV / 60.0);
    }

    // stop the wheel (it coasts down)
    public void stop() {
        setRpm(0);
    }

    // the speed we asked for
    public double getTargetRpm() {
        return targetRpm;
    }

    // how fast the wheel is REALLY spinning right now
    // same math as setRpm but backwards
    public double getRpm() {
        if (motor == null) return 0;

        // ticks per second -> motor rpm. example: 1400 x 60 / 28 = 3000
        double motorRpm = motor.getVelocity() / Constants.FLYWHEEL_TICKS_PER_REV * 60.0;

        // motor rpm -> wheel rpm
        return motorRpm * Constants.FLYWHEEL_RATIO;
    }

    // false = the motor isnt in the config. opmodes use this to show a warning
    public boolean isConnected() {
        return motor != null;
    }
}
