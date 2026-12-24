// which folder this file is in
package org.firstinspires.ftc.teamcode.testing;

// LynxModule = the Control Hub and Expansion Hub
import com.qualcomm.hardware.lynx.LynxModule;
// OpMode = a program you can run from the Driver Hub
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
// TeleOp = puts it in the TeleOp list on the Driver Hub
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// our drivetrain class
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
// our file with the numbers
import org.firstinspires.ftc.teamcode.utils.Constants;

// shows up as "MecanumDrive" in the Testing group
@TeleOp(name = "MecanumDrive", group = "Testing")
// extends OpMode = this class is an OpMode, so it gets init, loop, stop, gamepad1 and telemetry
public class TeleOp_MecanumDrive extends OpMode {
    // how fast one wheel spins when you hold X, Y, A or B. 0.3 = 30 percent
    private static final double WHEEL_TEST_POWER = 0.3;

    // makes our drivetrain so we can use it below
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();

    // the time the last loop ran, used to see how fast the code is running
    private long lastLoopNs = 0;

    // @Override = OpMode already has an init, use ours instead
    // init runs once when you press INIT
    @Override
    public void init() {
        // go through each hub thats plugged in, one at a time
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            // read all the sensors in one go each loop, which makes the code faster
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // finds the 4 motors and gets them ready
        drive.init(hardwareMap);
    }

    // loop runs over and over after you press START
    @Override
    public void loop() {
        // left stick up/down = forward and back. the stick gives - when you push up, so the - flips it
        double forward = deadband(-gamepad1.left_stick_y);
        // left stick left/right = strafe
        double strafe = deadband(gamepad1.left_stick_x);
        // right stick left/right = turn
        double rotate = deadband(gamepad1.right_stick_x);
        // holding right bumper = slow speed, not holding it = full speed
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;

        // the name of the wheel being tested, for the screen
        String wheel = "none";
        // hold X = only the front left wheel spins, the other 3 get 0
        if (gamepad1.x) {
            wheel = "front left";
            drive.setPowers(WHEEL_TEST_POWER, 0, 0, 0);
        // hold Y = only the front right wheel
        } else if (gamepad1.y) {
            wheel = "front right";
            drive.setPowers(0, WHEEL_TEST_POWER, 0, 0);
        // hold A = only the back left wheel
        } else if (gamepad1.a) {
            wheel = "back left";
            drive.setPowers(0, 0, WHEEL_TEST_POWER, 0);
        // hold B = only the back right wheel
        } else if (gamepad1.b) {
            wheel = "back right";
            drive.setPowers(0, 0, 0, WHEEL_TEST_POWER);
        // none of those buttons = drive normally with the sticks
        } else {
            drive.drive(forward, strafe, rotate, speed);
        }

        // the time right now, in nanoseconds
        long now = System.nanoTime();
        // how long the last loop took. dividing by 1e6 (1 million) turns nanoseconds into milliseconds
        // the first loop has nothing to compare to, so it shows 0
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        // save the time for the next loop
        lastLoopNs = now;

        // warn us if a motor wasnt found. ! means "not"
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR: check the config names");
        // show the stick numbers. %.2f = a number with 2 decimals
        telemetry.addData("Sticks", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, rotate);
        // show if slow mode is on
        telemetry.addData("Slow (RB)", gamepad1.right_bumper ? "ON" : "off");
        // show which wheel is being tested
        telemetry.addData("One wheel (X Y A B)", wheel);
        // show how long each loop takes. lower is better
        telemetry.addData("Loop ms", "%.1f", loopMs);
        // send it all to the Driver Hub screen. nothing shows up without this
        telemetry.update();
    }

    // sticks dont always go back to exactly 0, so tiny numbers count as 0 and the robot doesnt creep
    private double deadband(double stick) {
        // smaller than the deadband (0.05)? use 0. if not, use the real stick number
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // stop runs once when you press STOP
    @Override
    public void stop() {
        // turn off all 4 motors
        drive.stop();
    }
}
