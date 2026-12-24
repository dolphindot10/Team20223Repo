package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class MecanumDriveSubsystemRobot {
    private DcMotor frontLeft, backLeft, frontRight, backRight;

    public void init(HardwareMap hwMap) {
        frontLeft = setup(hwMap, Constants.FRONT_LEFT_MOTOR_NAME, Constants.FRONT_LEFT_REVERSED);
        backLeft = setup(hwMap, Constants.BACK_LEFT_MOTOR_NAME, Constants.BACK_LEFT_REVERSED);
        frontRight = setup(hwMap, Constants.FRONT_RIGHT_MOTOR_NAME, Constants.FRONT_RIGHT_REVERSED);
        backRight = setup(hwMap, Constants.BACK_RIGHT_MOTOR_NAME, Constants.BACK_RIGHT_REVERSED);
    }

    private DcMotor setup(HardwareMap hwMap, String name, boolean reversed) {
        DcMotor motor = hwMap.tryGet(DcMotor.class, name);
        if (motor == null) return null;

        motor.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    public boolean isConnected() {
        return frontLeft != null && backLeft != null && frontRight != null && backRight != null;
    }

    public void drive(double forward, double strafe, double rotate, double maxSpeed) {
        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;

        double maxPower = 1.0;
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        setPowers(
                maxSpeed * frontLeftPower / maxPower,
                maxSpeed * frontRightPower / maxPower,
                maxSpeed * backLeftPower / maxPower,
                maxSpeed * backRightPower / maxPower);
    }

    public void setPowers(double fl, double fr, double bl, double br) {
        if (!isConnected()) return;
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    public void stop() {
        setPowers(0, 0, 0, 0);
    }
}
