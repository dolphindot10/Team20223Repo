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
// group = which list its in on the driver station
@TeleOp(name = "MecanumDrive", group = "Testing")
// extends OpMode means the robot runs our init, loop and stop for us
// class = one file of code with a name. public = other files can see it
public class TeleOp_MecanumDrive extends OpMode {
    // power for testing one wheel. final = it never changes
    // private = only this file can use it. static = there is only one copy
    // double = a number with decimals. motor power goes from -1 to 1, so 0.3 is slow
    private static final double WHEEL_TEST_POWER = 0.3;

    // makes the drive part of the robot so we can use it below
    // new = make one. now "drive" means the 4 wheels
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();

    // when the last loop happened, in nanoseconds
    // long = a really big whole number. a billion nanoseconds = 1 second
    private long lastLoopNs = 0;

    // init runs one time when you press INIT
    // Override = FTC already has an empty init, we are writing our own
    @Override
    // void = this does something but doesnt give back an answer
    public void init() {
        // goes through every hub (control hub and expansion hub)
        // for = do this once for each hub in the list
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            // reads all the sensors at once, so the loop is faster
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // finds the 4 drive motors in the config
        // hardwareMap = the list of everything in the driver station config
        drive.init(hardwareMap);
    }

    // loop runs over and over after START, many times a second
    @Override
    public void loop() {
        // stick up gives a negative number, so the minus makes up = forward
        // gamepad1 = player 1s controller. the stick gives -1 to 1
        // deadband is a method at the bottom of this file. it ignores tiny stick wiggles
        double forward = deadband(-gamepad1.left_stick_y);
        // strafe = slide sideways
        // right is already positive here, so no minus
        double strafe = deadband(gamepad1.left_stick_x);
        // right stick turns the robot
        double rotate = deadband(gamepad1.right_stick_x);
        // the ? : means if R1 is held use the slow speed, if not use 1.0
        // same as: if R1 held then SLOW_DRIVE_SPEED, else 1.0
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;

        // text that says which wheel we are testing
        // String = text, always in quotes
        String wheel = "none";
        // hold a button to spin only one wheel. square = front left
        // if = only do this when its true. gamepad1.x is true while you hold square
        // the code says x y a b, thats square triangle cross circle on a ps5 controller
        if (gamepad1.x) {
            wheel = "front left";
            // order is front left, front right, back left, back right
            // front left gets 0.3 and the other 3 get 0
            drive.setPowers(WHEEL_TEST_POWER, 0, 0, 0);
        } else if (gamepad1.y) {
            // else if = only checked when the one above was false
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
            // the subsystem does the mecanum math and runs the motors
            drive.drive(forward, strafe, rotate, speed);
        }

        // the time right now
        // System.nanoTime() is like a stopwatch thats always running
        long now = System.nanoTime();
        // how long one loop took in milliseconds. first loop has nothing to compare so its 0
        // now minus last time = how long it took. / 1e6 turns nanoseconds into milliseconds
        // == asks "are these the same". one = means "save this"
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        // remember this time for the next loop
        lastLoopNs = now;

        // ! means not. so if a motor is not found, say it on the screen
        // isConnected is false if any of the 4 motors wasnt found
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR: check the config names");
        // telemetry = words on the driver station. %.2f = a number with 2 decimals
        // first is the label, then how to show it, then the numbers that fill in each %
        telemetry.addData("Sticks", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, rotate);
        // shows ON or off. RB is the same button as R1
        telemetry.addData("Slow (RB)", gamepad1.right_bumper ? "ON" : "off");
        telemetry.addData("One wheel (X Y A B)", wheel);
        telemetry.addData("Loop ms", "%.1f", loopMs);
        // nothing shows up until this line
        telemetry.update();
    }

    // sticks never rest at exactly 0, so tiny numbers count as 0
    // DEADBAND = a small zone around the middle of the stick that we ignore
    // let go of a stick and it might still say 0.02, so the robot could creep by itself
    // examples with a deadband of 0.05: 0.02 gives 0, -0.03 gives 0, 0.5 stays 0.5
    private double deadband(double stick) {
        // return = give back an answer. Math.abs takes off the minus sign, so it works both ways
        // ? 0 : stick means if its tiny give 0, if not give the real number
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // runs one time when you press STOP
    @Override
    // always turn motors off here so nothing keeps moving
    public void stop() {
        // wheels off
        drive.stop();
    }
}
