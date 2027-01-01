package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;

@TeleOp(name = "MecanumDrive", group = "Testing")
public class TeleOp_MecanumDrive extends OpMode {
    private static final double WHEEL_TEST_POWER = 0.3;

    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();

    private long lastLoopNs = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive.init(hardwareMap);
    }

    @Override
    public void loop() {
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;

        String wheel = "none";
        if (gamepad1.x) {
            wheel = "front left";
            drive.setPowers(WHEEL_TEST_POWER, 0, 0, 0);
        } else if (gamepad1.y) {
            wheel = "front right";
            drive.setPowers(0, WHEEL_TEST_POWER, 0, 0);
        } else if (gamepad1.a) {
            wheel = "back left";
            drive.setPowers(0, 0, WHEEL_TEST_POWER, 0);
        } else if (gamepad1.b) {
            wheel = "back right";
            drive.setPowers(0, 0, 0, WHEEL_TEST_POWER);
        } else {
            drive.drive(forward, strafe, rotate, speed);
        }

        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR: check the config names");
        telemetry.addData("Sticks", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, rotate);
        telemetry.addData("Slow (RB)", gamepad1.right_bumper ? "ON" : "off");
        telemetry.addData("One wheel (X Y A B)", wheel);
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
