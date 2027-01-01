package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

// a subsystem = one part of the robot. this one is the 4 drive wheels
// teleop and auto both use this, they never touch the motors themselves
public class MecanumDriveSubsystemRobot {
    // the 4 motors. private = only this file can touch them
    private DcMotor frontLeft, backLeft, frontRight, backRight;

    // finds all 4 motors. names and directions come from utils/Constants
    public void init(HardwareMap hwMap) {
        frontLeft = setup(hwMap, Constants.FRONT_LEFT_MOTOR_NAME, Constants.FRONT_LEFT_REVERSED);
        backLeft = setup(hwMap, Constants.BACK_LEFT_MOTOR_NAME, Constants.BACK_LEFT_REVERSED);
        frontRight = setup(hwMap, Constants.FRONT_RIGHT_MOTOR_NAME, Constants.FRONT_RIGHT_REVERSED);
        backRight = setup(hwMap, Constants.BACK_RIGHT_MOTOR_NAME, Constants.BACK_RIGHT_REVERSED);
    }

    // sets up one motor, so we dont write this 4 times
    private DcMotor setup(HardwareMap hwMap, String name, boolean reversed) {
        // looks for the name in the config. gives null (nothing) if its not there, so no crash
        DcMotor motor = hwMap.tryGet(DcMotor.class, name);
        // not in the config, so stop here
        if (motor == null) return null;

        // motors on the left and right face opposite ways, so one side is reversed
        motor.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        // just use power, dont try to hold a speed
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // power 0 = hold still, not coast
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // hand the finished motor back
        return motor;
    }

    // true only if all 4 were found. && means and
    public boolean isConnected() {
        return frontLeft != null && backLeft != null && frontRight != null && backRight != null;
    }

    // turns forward, strafe and turn into 4 wheel powers
    public void drive(double forward, double strafe, double rotate, double maxSpeed) {
        // mecanum math. each wheel adds or subtracts to push the right way
        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;

        // adding can go over 1, but a motor cant. find the biggest one
        double maxPower = 1.0;
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        // divide all 4 by the biggest, so the robot still goes the right direction
        setPowers(
                maxSpeed * frontLeftPower / maxPower,
                maxSpeed * frontRightPower / maxPower,
                maxSpeed * backLeftPower / maxPower,
                maxSpeed * backRightPower / maxPower);
    }

    // sends the powers to the motors
    public void setPowers(double fl, double fr, double bl, double br) {
        // dont drive with a wheel missing, the robot would spin
        if (!isConnected()) return;
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    // all wheels off
    public void stop() {
        setPowers(0, 0, 0, 0);
    }
}
