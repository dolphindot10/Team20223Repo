package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

// a subsystem = one part of the robot. this one is the 4 drive wheels
// teleop and auto both use this, they never touch the motors themselves
public class MecanumDriveSubsystemRobot {
    // the 4 motors. private = only this file can touch them
    // DcMotor = the type for a motor. these are empty (null) until init finds them
    private DcMotor frontLeft, backLeft, frontRight, backRight;

    // finds all 4 motors. names and directions come from utils/Constants
    public void init(HardwareMap hwMap) {
        // each line: look for this name, set its direction, save it
        frontLeft = setup(hwMap, Constants.FRONT_LEFT_MOTOR_NAME, Constants.FRONT_LEFT_REVERSED);
        backLeft = setup(hwMap, Constants.BACK_LEFT_MOTOR_NAME, Constants.BACK_LEFT_REVERSED);
        frontRight = setup(hwMap, Constants.FRONT_RIGHT_MOTOR_NAME, Constants.FRONT_RIGHT_REVERSED);
        backRight = setup(hwMap, Constants.BACK_RIGHT_MOTOR_NAME, Constants.BACK_RIGHT_REVERSED);
    }

    // sets up one motor, so we dont write this 4 times
    // hwMap is the config list, name is what to look for, reversed is true or false
    // DcMotor in front of the name means it gives back a motor
    private DcMotor setup(HardwareMap hwMap, String name, boolean reversed) {
        // looks for the name in the config. gives null (nothing) if its not there, so no crash
        // tryGet = look for it. the normal get would crash if its missing
        DcMotor motor = hwMap.tryGet(DcMotor.class, name);
        // not in the config, so stop here
        // null = nothing is there. using a null motor would crash the program
        if (motor == null) return null;

        // motors on the left and right face opposite ways, so one side is reversed
        // both sides have to push the same way when we say forward
        motor.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        // just use power, dont try to hold a speed
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // power 0 = hold still, not coast
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // hand the finished motor back
        return motor;
    }

    // true only if all 4 were found. && means and
    // boolean = true or false. != means not equal, so this asks if each one is there
    public boolean isConnected() {
        return frontLeft != null && backLeft != null && frontRight != null && backRight != null;
    }

    // turns forward, strafe and turn into 4 wheel powers
    // forward, strafe and rotate are -1 to 1. maxSpeed 1.0 = full speed, 0.35 = slow
    public void drive(double forward, double strafe, double rotate, double maxSpeed) {
        // mecanum math. each wheel adds or subtracts to push the right way
        // example: only forward 0.5 = all 4 wheels get 0.5, so it goes straight
        // strafe and rotate have different + and - on each wheel, thats why it slides or spins
        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;

        // adding can go over 1, but a motor cant. find the biggest one
        // example: forward 1 and strafe 1 makes front left 2. too much
        double maxPower = 1.0;
        // Math.max gives the bigger of two numbers. after 4 lines we have the biggest wheel
        // it starts at 1.0, so if nothing is over 1 we divide by 1 and nothing changes
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        // divide all 4 by the biggest, so the robot still goes the right direction
        // example: 2 and 1 become 1 and 0.5. maxSpeed is the slow button
        setPowers(
                maxSpeed * frontLeftPower / maxPower,
                maxSpeed * frontRightPower / maxPower,
                maxSpeed * backLeftPower / maxPower,
                maxSpeed * backRightPower / maxPower);
    }

    // sends the powers to the motors
    // fl = front left, fr = front right, bl = back left, br = back right
    public void setPowers(double fl, double fr, double bl, double br) {
        // dont drive with a wheel missing, the robot would spin
        if (!isConnected()) return;
        // this is where the wheels really get power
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
