package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class FlywheelSubsystem {
    private final String name;
    private final boolean reversed;

    private DcMotorEx motor;

    private double targetRpm = 0;

    public FlywheelSubsystem(String name, boolean reversed) {
        this.name = name;
        this.reversed = reversed;
    }

    public void init(HardwareMap hwMap) {
        motor = hwMap.tryGet(DcMotorEx.class, name);

        if (motor == null) return;

        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                Constants.FLYWHEEL_P, Constants.FLYWHEEL_I, Constants.FLYWHEEL_D, Constants.FLYWHEEL_F));

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void setRpm(double rpm) {
        targetRpm = rpm;

        if (motor == null) return;

        if (rpm <= 0) {
            motor.setPower(0);
            return;
        }

        double motorRpm = rpm / Constants.FLYWHEEL_RATIO;

        motor.setVelocity(motorRpm * Constants.FLYWHEEL_TICKS_PER_REV / 60.0);
    }

    public void stop() {
        setRpm(0);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getRpm() {
        if (motor == null) return 0;

        double motorRpm = motor.getVelocity() / Constants.FLYWHEEL_TICKS_PER_REV * 60.0;

        return motorRpm * Constants.FLYWHEEL_RATIO;
    }

    public boolean isConnected() {
        return motor != null;
    }

    public String getName() {
        return name;
    }
}
