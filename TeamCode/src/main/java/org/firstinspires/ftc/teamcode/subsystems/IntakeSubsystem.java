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
    private DcMotorEx intakeMotor;
    // the last power we sent
    private double currentPower = 0.0;

    // find the motor
    public void init(HardwareMap hwMap) {
        intakeMotor = hwMap.tryGet(DcMotorEx.class, Constants.INTAKE_MOTOR_NAME);
        // != null means we found it
        if (intakeMotor != null) {
            // stop right away at power 0, so it doesnt pull in ball 5
            intakeMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            // flip INTAKE_REVERSED in Constants if it spits balls out
            intakeMotor.setDirection(Constants.INTAKE_REVERSED
                    ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        }
        // start with it off
        stop();
    }

    // old robot, nothing uses these 3 anymore
    public void runActive(double runtimeSeconds) {
        setPower(INTAKE_POWER);
    }

    public void runReverse() {
        setPower(REVERSE_POWER);
    }

    public void runPower(double power) {
        setPower(power);
    }

    // + pulls in, - spits out. everything uses this one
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
    public double getPower() {
        return currentPower;
    }

    // nothing uses this right now
    public double getRPM() {
        if (intakeMotor == null) return 0.0;
        return (intakeMotor.getVelocity() / TICKS_PER_REV) * 60.0;
    }
}
