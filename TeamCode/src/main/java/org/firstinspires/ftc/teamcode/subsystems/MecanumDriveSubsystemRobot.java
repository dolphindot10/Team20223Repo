// which folder this file is in
package org.firstinspires.ftc.teamcode.subsystems;

// DcMotor = lets us control a motor
import com.qualcomm.robotcore.hardware.DcMotor;
// HardwareMap = the list of everything in the Driver Hub config
import com.qualcomm.robotcore.hardware.HardwareMap;

// Constants = our file with the motor names, directions and speeds
import org.firstinspires.ftc.teamcode.utils.Constants;

// this class is the drivetrain. OpModes tell it how to move and it runs the 4 motors
// front of the robot = the intake end
public class MecanumDriveSubsystemRobot {
    // makes 4 motor variables. they are empty (null) until init fills them in
    // private = only this file can touch them
    private DcMotor frontLeft, backLeft, frontRight, backRight;

    // runs once when you press INIT. hwMap = the config list, the OpMode gives it to us
    public void init(HardwareMap hwMap) {
        // each line gets one motor ready: its config name, then if its reversed (true) or not (false)
        // left motors are not reversed, right motors are. the 90 degree gears in the CAD make it that way
        frontLeft = setup(hwMap, Constants.FRONT_LEFT_MOTOR_NAME, Constants.FRONT_LEFT_REVERSED);
        backLeft = setup(hwMap, Constants.BACK_LEFT_MOTOR_NAME, Constants.BACK_LEFT_REVERSED);
        frontRight = setup(hwMap, Constants.FRONT_RIGHT_MOTOR_NAME, Constants.FRONT_RIGHT_REVERSED);
        backRight = setup(hwMap, Constants.BACK_RIGHT_MOTOR_NAME, Constants.BACK_RIGHT_REVERSED);
    }

    // gets ONE motor ready and hands it back. init uses it 4 times so we dont write this 4 times
    private DcMotor setup(HardwareMap hwMap, String name, boolean reversed) {
        // look for the motor by its config name. tryGet gives null if its missing, instead of crashing
        DcMotor motor = hwMap.tryGet(DcMotor.class, name);
        // not in the config? stop here and give back null
        if (motor == null) return null;

        // pick which way is forward. "a ? b : c" means if a is true use b, if not use c
        // so reversed = true uses REVERSE, reversed = false uses FORWARD
        motor.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        // just send power, dont use the encoder. a loose encoder wire cant mess up driving this way
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // at 0 power the motor holds back the wheel, so the robot stops instead of rolling
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // hand the finished motor back to init
        return motor;
    }

    // true = all 4 motors were found, false = at least one is missing
    public boolean isConnected() {
        // != null means "not empty", && means "and"
        return frontLeft != null && backLeft != null && frontRight != null && backRight != null;
    }

    // robot centric drive. each number goes from -1 to 1
    // forward: + forward, - backward    strafe: + right, - left    rotate: + turn right, - turn left
    // maxSpeed: 1.0 = full speed, 0.35 = slow mode
    public void drive(double forward, double strafe, double rotate, double maxSpeed) {
        // how much power each wheel needs
        // forward is + on all 4, so all the wheels roll the same way
        // strafe is + on front left and back right, - on the other two. the rollers push the robot sideways
        // rotate is + on the left side, - on the right side, so the robot spins to the right
        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;

        // the lines above can add up to 3 (1 + 1 + 1), but a motor can only go up to 1
        // so we find the biggest power. it starts at 1.0 so small powers dont get changed
        double maxPower = 1.0;
        // Math.abs makes a negative number positive, Math.max keeps the bigger of the two
        // after these 4 lines maxPower is the biggest one
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        // divide all 4 by the biggest one so nothing goes over 1 and the robot still goes the right way
        // like 3, 1, 1, -1 turns into 1, 0.33, 0.33, -0.33
        // then times maxSpeed to slow all 4 down the same amount
        setPowers(
                maxSpeed * frontLeftPower / maxPower,
                maxSpeed * frontRightPower / maxPower,
                maxSpeed * backLeftPower / maxPower,
                maxSpeed * backRightPower / maxPower);
    }

    // sends a power to each motor. fl = front left, fr = front right, bl = back left, br = back right
    public void setPowers(double fl, double fr, double bl, double br) {
        // a motor is missing? do nothing, so the code doesnt crash
        if (!isConnected()) return;
        // each line sets one motor. 1 = full forward, 0 = stop, -1 = full backward
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    // stops the robot
    public void stop() {
        // 0 power to all 4 motors
        setPowers(0, 0, 0, 0);
    }
}
