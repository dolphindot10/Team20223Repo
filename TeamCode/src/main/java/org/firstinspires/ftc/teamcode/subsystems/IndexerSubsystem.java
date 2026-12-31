package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class IndexerSubsystem {
    private DcMotorEx motor;

    private double power = 0;

    public void init(HardwareMap hwMap) {
        motor = hwMap.tryGet(DcMotorEx.class, Constants.INDEXER_MOTOR_NAME);

        if (motor == null) motor = hwMap.tryGet(DcMotorEx.class, Constants.TRANSFER_MOTOR_NAME);

        if (motor == null) return;

        motor.setDirection(Constants.INDEXER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPower(double p) {
        power = p;

        if (motor != null) motor.setPower(p);
    }

    public void stop() {
        setPower(0);
    }

    public double getPower() {
        return power;
    }

    public double getRpm() {
        if (motor == null) return 0;

        return motor.getVelocity() / Constants.INDEXER_TICKS_PER_REV * 60.0;
    }

    public boolean isConnected() {
        return motor != null;
    }
}
