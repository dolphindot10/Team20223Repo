package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

// just the 2 flywheel motors, nothing else
// both get the same speed so they stay synced
public class ShooterTestSubsystem {

    private DcMotorEx left;
    private DcMotorEx right;
    private double targetRpm = 0;
    private boolean rightReversed = false;

    public void init(HardwareMap hwMap) {
        left = hwMap.get(DcMotorEx.class, TestConstants.SHOOTER_LEFT_MOTOR_NAME);
        right = hwMap.get(DcMotorEx.class, TestConstants.SHOOTER_RIGHT_MOTOR_NAME);

        // starts NOT reversed, triangle in the rpm  test flips it
        rightReversed = TestConstants.REVERSE_RIGHT_MOTOR;
        right.setDirection(rightReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // velocity mode needs both encoder cables plugged in
        PIDFCoefficients pidf = new PIDFCoefficients(
                TestConstants.P, TestConstants.I, TestConstants.D, TestConstants.F);
        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, dont brake the wheel
        }
    }

    // same speed to both, thats what keeps them synced
    public void setRpm(double rpm) {
        targetRpm = Math.max(0, Math.min(TestConstants.MAX_RPM, rpm));
        double ticksPerSec = targetRpm * TestConstants.TICKS_PER_REV / 60.0;
        left.setVelocity(ticksPerSec);
        right.setVelocity(ticksPerSec);
    }

    // spin just one motor, the other one stays off
    public void setOneRpm(boolean useLeft, double rpm) {
        targetRpm = Math.max(0, Math.min(TestConstants.MAX_RPM, rpm));
        double ticksPerSec = targetRpm * TestConstants.TICKS_PER_REV / 60.0;
        left.setVelocity(useLeft ? ticksPerSec : 0);
        right.setVelocity(useLeft ? 0 : ticksPerSec);
    }

    // flip which way the right motor spins. stops first so it doesnt slam
    public void flipRight() {
        stop();
        rightReversed = !rightReversed;
        right.setDirection(rightReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    public boolean isRightReversed() {
        return rightReversed;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getLeftRpm() {
        return Math.abs(left.getVelocity()) * 60.0 / TestConstants.TICKS_PER_REV;
    }

    public double getRightRpm() {
        return Math.abs(right.getVelocity()) * 60.0 / TestConstants.TICKS_PER_REV;
    }

    public void stop() {
        setRpm(0);
    }
}
