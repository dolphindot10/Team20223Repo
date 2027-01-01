package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class IntakeSubsystem {
    private static final double TICKS_PER_REV = 537.6;
    private static final double INTAKE_POWER = 1.0;
    private static final double REVERSE_POWER = -0.8;

    private DcMotorEx intakeMotor;
    private double currentPower = 0.0;

    public void init(HardwareMap hwMap) {
        intakeMotor = hwMap.tryGet(DcMotorEx.class, Constants.INTAKE_MOTOR_NAME);
        if (intakeMotor != null) {
            intakeMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            intakeMotor.setDirection(Constants.INTAKE_REVERSED
                    ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        }
        stop();
    }

    public void runActive(double runtimeSeconds) {
        setPower(INTAKE_POWER);
    }

    public void runReverse() {
        setPower(REVERSE_POWER);
    }

    public void runPower(double power) {
        setPower(power);
    }

    public void setPower(double power) {
        currentPower = power;
        if (intakeMotor != null) {
            intakeMotor.setPower(power);
        }
    }

    public void stop() {
        setPower(0.0);
    }

    public boolean isConnected() {
        return intakeMotor != null;
    }

    public double getPower() {
        return currentPower;
    }

    public double getRPM() {
        if (intakeMotor == null) return 0.0;
        return (intakeMotor.getVelocity() / TICKS_PER_REV) * 60.0;
    }
}
