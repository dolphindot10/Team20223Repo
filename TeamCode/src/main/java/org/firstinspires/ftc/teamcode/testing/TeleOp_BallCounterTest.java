package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.BallCounterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;

@TeleOp(name = "BallCounterTest", group = "Testing")
public class TeleOp_BallCounterTest extends OpMode {
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final BallCounterSubsystem balls = new BallCounterSubsystem();

    private double intakePower = Constants.INTAKE_START_POWER;

    private boolean lastUp, lastDown, lastLeft, lastRight, lastY, lastIn, lastFull;

    private long lastLoopNs = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive.init(hardwareMap);
        intake.init(hardwareMap);
        balls.init(hardwareMap);
    }

    @Override
    public void loop() {
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
        drive.drive(deadband(-gamepad1.left_stick_y), deadband(gamepad1.left_stick_x),
                deadband(gamepad1.right_stick_x), speed);

        balls.update(intake.getPower());

        if (gamepad1.y && !lastY) balls.setCount(0);
        if (gamepad1.dpad_up && !lastUp) balls.setNearCm(balls.getNearCm() + 0.5);
        if (gamepad1.dpad_down && !lastDown) balls.setNearCm(balls.getNearCm() - 0.5);
        if (gamepad1.dpad_right && !lastRight) intakePower = Math.min(1, intakePower + 0.1);
        if (gamepad1.dpad_left && !lastLeft) intakePower = Math.max(0, intakePower - 0.1);

        lastY = gamepad1.y;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        boolean in = gamepad1.right_trigger > 0.5;
        boolean out = gamepad1.left_trigger > 0.5;
        boolean full = balls.isFull();
        boolean canIntake = balls.canIntake(in);

        if (out) {
            intake.setPower(-intakePower);
        } else if (canIntake) {
            intake.setPower(intakePower);
        } else {
            intake.stop();
        }

        if (full && (!lastFull || (in && !lastIn))) {
            gamepad1.rumble(1.0, 1.0, Constants.FULL_RUMBLE_MS);
        }

        lastFull = full;
        lastIn = in;

        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR: check the config names");
        if (!intake.isConnected()) telemetry.addLine("NO INTAKE MOTOR: add " + Constants.INTAKE_MOTOR_NAME + " to the config");
        if (!balls.isConnected()) telemetry.addLine("NO BALL SENSOR, WONT STOP AT 4: add " + Constants.BALL_DISTANCE_NAME + " to the config");

        telemetry.addData("Balls", "%d / %d", balls.getCount(), Constants.MAX_BALLS);
        if (full) telemetry.addLine("FULL. let go of R2 and hold it again to keep going (L2 spits out, triangle clears)");
        telemetry.addData("Sensor", "%.1f cm  %s", balls.getDistanceCm(), balls.seesBall() ? "BALL" : "no ball");
        telemetry.addData("Ball if closer than (dpad up/down)", "%.1f cm", balls.getNearCm());
        telemetry.addData("Intake (R2 in, L2 out, dpad L/R)", "%.1f  running %.1f", intakePower, intake.getPower());
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
    }
}
