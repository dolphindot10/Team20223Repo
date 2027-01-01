package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.utils.Constants;

// one flywheel, the wheel that throws the ball. it holds a speed (rpm = turns per minute)
public class FlywheelSubsystem {
    // config name, and true if the motor is reversed
    private final String name;
    private final boolean reversed;

    // Ex = the kind that can hold a speed
    // empty until init finds it
    private DcMotorEx motor;

    // the speed we want
    private double targetRpm = 0;

    // you give it the name and the direction
    // constructor. we make 2 flywheels with this same file
    public FlywheelSubsystem(String name, boolean reversed) {
        this.name = name;
        this.reversed = reversed;
    }

    // runs once on INIT
    public void init(HardwareMap hwMap) {
        // find it
        motor = hwMap.tryGet(DcMotorEx.class, name);

        // not in the config
        if (motor == null) return;

        // flip it in Constants if it spins backwards
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // encoder back to 0. the encoder counts how far the motor turned
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // hold a speed, not just a power
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // how hard it works to hold the speed. F does most of it, P fixes the rest
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                Constants.FLYWHEEL_P, Constants.FLYWHEEL_I, Constants.FLYWHEEL_D, Constants.FLYWHEEL_F));

        // let it coast down. braking a fast wheel is hard on it
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // spin at this speed
    // example: setRpm(3000) = 3000 turns every minute
    public void setRpm(double rpm) {
        // remember it
        targetRpm = rpm;

        // no motor, so skip the rest
        if (motor == null) return;

        // 0 means off
        if (rpm <= 0) {
            motor.setPower(0);
            return;
        }

        // if there were gears the motor speed would be different. ratio is 1 so its the same
        double motorRpm = rpm / Constants.FLYWHEEL_RATIO;

        // the motor wants ticks per second, so turn rpm into that
        // example: 3000 rpm x 28 ticks / 60 seconds = 1400 ticks per second
        // the motor fixes itself after this, it gives more power when its too slow
        motor.setVelocity(motorRpm * Constants.FLYWHEEL_TICKS_PER_REV / 60.0);
    }

    // flywheel off
    public void stop() {
        setRpm(0);
    }

    // the speed we want
    public double getTargetRpm() {
        return targetRpm;
    }

    // the speed it really is
    // when a ball goes through, this number drops for a moment
    public double getRpm() {
        if (motor == null) return 0;

        // ticks per second back into rpm
        double motorRpm = motor.getVelocity() / Constants.FLYWHEEL_TICKS_PER_REV * 60.0;

        return motorRpm * Constants.FLYWHEEL_RATIO;
    }

    // false = not in the config
    public boolean isConnected() {
        return motor != null;
    }

    // gives the config name, so the screen can say which one is missing
    public String getName() {
        return name;
    }
}
