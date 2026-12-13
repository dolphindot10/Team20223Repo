package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.utils.Constants;

// new robot shooter. one motor spins the flywheel through a belt
public class FlywheelSubsystem {

    private DcMotorEx motor; // null if not in the config
    private double targetRpm = 0;

    public void init(HardwareMap hwMap) {
        motor = hwMap.tryGet(DcMotorEx.class, Constants.FLYWHEEL_MOTOR_NAME);
        if (motor == null) return;

        motor.setDirection(Constants.FLYWHEEL_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // velocity mode needs the encoder wire plugged in
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                Constants.FLYWHEEL_P, Constants.FLYWHEEL_I, Constants.FLYWHEEL_D, Constants.FLYWHEEL_F));

        // coast, dont brake a heavy wheel
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // spin the wheel at this rpm. 0 = stop
    public void setRpm(double rpm) {
        targetRpm = rpm;
        if (motor == null) return;
        if (rpm <= 0) {
            motor.setPower(0); // just let it coast down
            return;
        }
        // wheel rpm -> motor rpm -> ticks per second
        double motorRpm = rpm / Constants.FLYWHEEL_RATIO;
        motor.setVelocity(motorRpm * Constants.FLYWHEEL_TICKS_PER_REV / 60.0);
    }

    public void stop() {
        setRpm(0);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    // how fast the wheel is really spinning
    public double getRpm() {
        if (motor == null) return 0;
        double motorRpm = motor.getVelocity() / Constants.FLYWHEEL_TICKS_PER_REV * 60.0;
        return motorRpm * Constants.FLYWHEEL_RATIO;
    }

    // false = motor missing from the config
    public boolean isConnected() {
        return motor != null;
    }
}
