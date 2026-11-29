package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class MecanumDriveSubsystem {

    private static final double TICKS_PER_REV = 537.6;
    private static final double LEGACY_MAX_SPEED = 0.5;

    private DcMotorEx motorFrontLeft;
    private DcMotorEx motorFrontRight;
    private DcMotorEx motorBackLeft;
    private DcMotorEx motorBackRight;

    public void init(HardwareMap hardwareMap) {
        motorFrontLeft = hardwareMap.get(DcMotorEx.class, Constants.FRONT_LEFT_MOTOR_NAME);
        motorFrontRight = hardwareMap.get(DcMotorEx.class, Constants.FRONT_RIGHT_MOTOR_NAME);
        motorBackLeft = hardwareMap.get(DcMotorEx.class, Constants.BACK_LEFT_MOTOR_NAME);
        motorBackRight = hardwareMap.get(DcMotorEx.class, Constants.BACK_RIGHT_MOTOR_NAME);

        // which wheels are flipped is set in Constants
        motorFrontLeft.setDirection(direction(Constants.FRONT_LEFT_REVERSED));
        motorBackLeft.setDirection(direction(Constants.BACK_LEFT_REVERSED));
        motorFrontRight.setDirection(direction(Constants.FRONT_RIGHT_REVERSED));
        motorBackRight.setDirection(direction(Constants.BACK_RIGHT_REVERSED));

        // Set all four motors to brake when power is 0
        motorFrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorFrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorBackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorBackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Older drive call used by TeleOp_DriveIntake and TeleOp_VisionTest. Those were written when the
     * RIGHT side was the reversed one, so all inputs are negated to move the robot the same way as before.
     */
    public void drive(double forward, double strafe, double rotate) {
        driveRobotCentric(-forward, -strafe, -rotate, LEGACY_MAX_SPEED);
    }

    private static DcMotor.Direction direction(boolean reversed) {
        return reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD;
    }

    public void driveRobotCentric(double forward, double strafe, double rotate, double speedMultiplier) {
        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;

        // Normalize wheel powers so no motor exceeds 1.0 before applying speedMultiplier
        double maxPower = Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
        );

        if (maxPower > 1.0) {
            frontLeftPower /= maxPower;
            frontRightPower /= maxPower;
            backLeftPower /= maxPower;
            backRightPower /= maxPower;
        }

        motorFrontLeft.setPower(frontLeftPower * speedMultiplier);
        motorFrontRight.setPower(frontRightPower * speedMultiplier);
        motorBackLeft.setPower(backLeftPower * speedMultiplier);
        motorBackRight.setPower(backRightPower * speedMultiplier);
    }

    public void driveFieldCentric(double forward, double strafe, double rotate,
                                  double headingRadians, double speedMultiplier) {
        // Rotate the joystick input by the robot's heading so "forward" is always away from the driver.
        double cos = Math.cos(-headingRadians);
        double sin = Math.sin(-headingRadians);
        double rotStrafe = strafe * cos - forward * sin;
        double rotForward = strafe * sin + forward * cos;

        driveRobotCentric(rotForward, rotStrafe, rotate, speedMultiplier);
    }

    public void stop() {
        motorFrontLeft.setPower(0);
        motorFrontRight.setPower(0);
        motorBackLeft.setPower(0);
        motorBackRight.setPower(0);
    }

    public double getRPMFrontLeft() {
        return rpm(motorFrontLeft);
    }

    public double getRPMBackLeft() {
        return rpm(motorBackLeft);
    }

    public double getRPMFrontRight() {
        return rpm(motorFrontRight);
    }

    public double getRPMBackRight() {
        return rpm(motorBackRight);
    }

    private static double rpm(DcMotorEx motor) {
        if (motor == null) return 0.0;
        return (motor.getVelocity() / TICKS_PER_REV) * 60.0;
    }
}
