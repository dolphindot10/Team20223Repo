package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

// the intake, one motor that pulls balls in
public class IntakeSubsystem {

    // old robot number, only getRPM uses it
    private static final double TICKS_PER_REV = 537.6;
    // only the 3 old methods below use these two. the real power is INTAKE_POWER in utils/Constants
    private static final double INTAKE_POWER = 1.0;
    private static final double REVERSE_POWER = -0.8;

    // the motor, null if its not in the config
    // DcMotorEx = a motor that can also tell us its speed
    private DcMotorEx intakeMotor;
    // the last power we sent
    // saved here so the ball counter can ask for it
    private double currentPower = 0.0;

    // find the motor
    // the opmode calls this once when you press INIT
    public void init(HardwareMap hwMap) {
        intakeMotor = hwMap.tryGet(DcMotorEx.class, Constants.INTAKE_MOTOR_NAME);
        // != null means we found it
        // only set it up if its there, or the program would crash
        if (intakeMotor != null) {
            // stop right away at power 0, so it doesnt pull in ball 5
            intakeMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            // flip INTAKE_REVERSED in Constants if it spits balls out
            intakeMotor.setDirection(Constants.INTAKE_REVERSED
                    ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        }
        // start with it off
        // calls our own stop method down below
        stop();
    }

    // old robot, nothing uses these 3 anymore
    public void runActive(double runtimeSeconds) {
        setPower(INTAKE_POWER);
    }

    // old, spits out
    public void runReverse() {
        setPower(REVERSE_POWER);
    }

    // old, same as setPower
    public void runPower(double power) {
        setPower(power);
    }

    // + pulls in, - spits out. everything uses this one
    // example: 0.8 = pull in, -0.8 = spit out, 0 = off
    public void setPower(double power) {
        // remember it, the ball counter needs to know which way we spin
        currentPower = power;
        // skip this if there is no motor
        if (intakeMotor != null) {
            intakeMotor.setPower(power);
        }
    }

    // intake off
    public void stop() {
        setPower(0.0);
    }

    // false = intake motor missing from the config
    public boolean isConnected() {
        return intakeMotor != null;
    }

    // what power its running at right now
    // other files cant touch currentPower because its private, so they ask with this
    public double getPower() {
        return currentPower;
    }

    // nothing uses this right now
    public double getRPM() {
        if (intakeMotor == null) return 0.0;
        return (intakeMotor.getVelocity() / TICKS_PER_REV) * 60.0;
    }
}
