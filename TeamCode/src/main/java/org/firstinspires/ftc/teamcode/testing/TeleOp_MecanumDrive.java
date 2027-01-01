// READ THIS FILE FIRST. its the smallest full program, just driving
// package = which folder this file is in
package org.firstinspires.ftc.teamcode.testing;

// import = tools from other files that we want to use here
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;

// puts this on the driver station list under the name MecanumDrive
@TeleOp(name = "MecanumDrive", group = "Testing")
// extends OpMode means the robot runs our init, loop and stop for us
public class TeleOp_MecanumDrive extends OpMode {
    // power for testing one wheel. final = it never changes
    private static final double WHEEL_TEST_POWER = 0.3;

    // makes the drive part of the robot so we can use it below
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();

    // when the last loop happened, in nanoseconds
    private long lastLoopNs = 0;

    // init runs one time when you press INIT
    @Override
    public void init() {
        // goes through every hub (control hub and expansion hub)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            // reads all the sensors at once, so the loop is faster
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // finds the 4 drive motors in the config
        drive.init(hardwareMap);
    }

    // loop runs over and over after START, many times a second
    @Override
    public void loop() {
        // stick up gives a negative number, so the minus makes up = forward
        double forward = deadband(-gamepad1.left_stick_y);
        // strafe = slide sideways
        double strafe = deadband(gamepad1.left_stick_x);
        // right stick turns the robot
        double rotate = deadband(gamepad1.right_stick_x);
        // the ? : means if R1 is held use the slow speed, if not use 1.0
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;

        // text that says which wheel we are testing
        String wheel = "none";
        // hold a button to spin only one wheel. square = front left
        if (gamepad1.x) {
            wheel = "front left";
            // order is front left, front right, back left, back right
            drive.setPowers(WHEEL_TEST_POWER, 0, 0, 0);
        } else if (gamepad1.y) {
            // triangle = front right
            wheel = "front right";
            drive.setPowers(0, WHEEL_TEST_POWER, 0, 0);
        } else if (gamepad1.a) {
            // cross = back left
            wheel = "back left";
            drive.setPowers(0, 0, WHEEL_TEST_POWER, 0);
        } else if (gamepad1.b) {
            // circle = back right
            wheel = "back right";
            drive.setPowers(0, 0, 0, WHEEL_TEST_POWER);
        } else {
            // no button held, so drive like normal
            drive.drive(forward, strafe, rotate, speed);
        }

        // the time right now
        long now = System.nanoTime();
        // how long one loop took in milliseconds. first loop has nothing to compare so its 0
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        // remember this time for the next loop
        lastLoopNs = now;

        // ! means not. so if a motor is not found, say it on the screen
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR: check the config names");
        // telemetry = words on the driver station. %.2f = a number with 2 decimals
        telemetry.addData("Sticks", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, rotate);
        telemetry.addData("Slow (RB)", gamepad1.right_bumper ? "ON" : "off");
        telemetry.addData("One wheel (X Y A B)", wheel);
        telemetry.addData("Loop ms", "%.1f", loopMs);
        // nothing shows up until this line
        telemetry.update();
    }

    // sticks never rest at exactly 0, so tiny numbers count as 0
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // runs one time when you press STOP
    @Override
    public void stop() {
        // wheels off
        drive.stop();
    }
}
