package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.BallCounterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;

// test for the ball sensor. use it to find BALL_NEAR_CM
@TeleOp(name = "BallCounterTest", group = "Testing")
public class TeleOp_BallCounterTest extends OpMode {
    // the parts this test uses
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final BallCounterSubsystem balls = new BallCounterSubsystem();

    // you can change this with dpad left and right
    private double intakePower = Constants.INTAKE_START_POWER;

    // buttons from the last loop
    private boolean lastUp, lastDown, lastLeft, lastRight, lastY, lastIn, lastFull;

    private long lastLoopNs = 0;

    // runs once on INIT
    @Override
    public void init() {
        // faster sensor reading
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find the hardware
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        balls.init(hardwareMap);
    }

    // runs over and over after START
    @Override
    public void loop() {
        // drive around, R1 = slow
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
        // same driving as the others, just written in one line
        drive.drive(deadband(-gamepad1.left_stick_y), deadband(gamepad1.left_stick_x),
                deadband(gamepad1.right_stick_x), speed);

        // check the sensor
        balls.update(intake.getPower());

        // triangle = count back to 0. dpad up / down changes how close counts as a ball
        if (gamepad1.y && !lastY) balls.setCount(0);
        // half a cm each press. put the number that works in BALL_NEAR_CM
        if (gamepad1.dpad_up && !lastUp) balls.setNearCm(balls.getNearCm() + 0.5);
        if (gamepad1.dpad_down && !lastDown) balls.setNearCm(balls.getNearCm() - 0.5);
        // right = faster, left = slower
        if (gamepad1.dpad_right && !lastRight) intakePower = Math.min(1, intakePower + 0.1);
        if (gamepad1.dpad_left && !lastLeft) intakePower = Math.max(0, intakePower - 0.1);

        // remember the buttons
        lastY = gamepad1.y;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // R2 = in, L2 = out
        boolean in = gamepad1.right_trigger > 0.5;
        boolean out = gamepad1.left_trigger > 0.5;
        boolean full = balls.isFull();
        // stops at 4 until they let go and hold again
        // same rule as the match teleop, so what you test here is what you get
        boolean canIntake = balls.canIntake(in);

        // out, in, or off
        if (out) {
            intake.setPower(-intakePower);
        } else if (canIntake) {
            intake.setPower(intakePower);
        } else {
            intake.stop();
        }

        // shake at 4, and every time they press R2 while its full
        if (full && (!lastFull || (in && !lastIn))) {
            gamepad1.rumble(1.0, 1.0, Constants.FULL_RUMBLE_MS);
        }

        lastFull = full;
        lastIn = in;

        // loop time
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // the rest is words on the screen
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR: check the config names");
        if (!intake.isConnected()) telemetry.addLine("NO INTAKE MOTOR: add " + Constants.INTAKE_MOTOR_NAME + " to the config");
        if (!balls.isConnected()) telemetry.addLine("NO BALL SENSOR, WONT STOP AT 4: add " + Constants.BALL_DISTANCE_NAME + " to the config");

        telemetry.addData("Balls", "%d / %d", balls.getCount(), Constants.MAX_BALLS);
        if (full) telemetry.addLine("FULL. let go of R2 and hold it again to keep going (L2 spits out, triangle clears)");
        // roll a ball past slowly and watch this. it should say BALL one time for each ball
        telemetry.addData("Sensor", "%.1f cm  %s", balls.getDistanceCm(), balls.seesBall() ? "BALL" : "no ball");
        telemetry.addData("Ball if closer than (dpad up/down)", "%.1f cm", balls.getNearCm());
        telemetry.addData("Intake (R2 in, L2 out, dpad L/R)", "%.1f  running %.1f", intakePower, intake.getPower());
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    // tiny stick numbers count as 0
    // deadband = the small zone around the middle of the stick that we ignore
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // runs once on STOP
    @Override
    public void stop() {
        drive.stop();
        intake.stop();
    }
}
