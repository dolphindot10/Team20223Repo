package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.BallCounterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;

@TeleOp(name = "IntakeTransfer", group = "Testing")
public class TeleOp_IntakeTransfer extends OpMode {
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final IndexerSubsystem transfer = new IndexerSubsystem();
    private final BallCounterSubsystem balls = new BallCounterSubsystem();

    private double intakePower = Constants.INTAKE_START_POWER;
    private double transferPower = Constants.INDEXER_START_POWER;
    private double rollPower = Constants.INTAKE_DRIVE_POWER;

    private boolean lastUp, lastDown, lastLeft, lastRight, lastX, lastB, lastFull;

    private long lastLoopNs = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive.init(hardwareMap);
        intake.init(hardwareMap);
        transfer.init(hardwareMap);
        balls.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        showMissing();
        telemetry.addLine("R2 both   R1 intake   L1 transfer   L2 both backwards");
        telemetry.addLine("IT DRIVES FORWARD BY ITSELF WHILE INTAKING");
        telemetry.update();
    }

    @Override
    public void loop() {
        balls.update(intake.getPower());

        if (gamepad1.y) balls.setCount(0);

        if (gamepad1.dpad_up && !lastUp) transferPower += 0.1;
        if (gamepad1.dpad_down && !lastDown) transferPower -= 0.1;
        if (gamepad1.dpad_right && !lastRight) intakePower += 0.1;
        if (gamepad1.dpad_left && !lastLeft) intakePower -= 0.1;

        if (gamepad1.b && !lastB) rollPower += 0.05;
        if (gamepad1.x && !lastX) rollPower -= 0.05;

        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        intakePower = Math.max(0, Math.min(1, intakePower));
        transferPower = Math.max(0, Math.min(1, transferPower));
        rollPower = Math.max(0, Math.min(0.5, rollPower));

        boolean both = gamepad1.right_trigger > 0.5;
        boolean backwards = gamepad1.left_trigger > 0.5;
        boolean full = balls.isFull();
        boolean canIntake = balls.canIntake(both || gamepad1.right_bumper);

        if (backwards) {
            intake.setPower(-intakePower);
            transfer.setPower(-transferPower);
        } else {
            intake.setPower(canIntake ? intakePower : 0);
            transfer.setPower(both || gamepad1.left_bumper ? transferPower : 0);
        }

        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);
        if (intake.getPower() > 0 && forward == 0) forward = rollPower;
        drive.drive(forward, strafe, rotate, 1.0);

        if (full && !lastFull) gamepad1.rumble(1.0, 1.0, Constants.FULL_RUMBLE_MS);
        lastFull = full;

        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        showMissing();
        telemetry.addData("Balls", "%d / %d", balls.getCount(), Constants.MAX_BALLS);
        if (full) telemetry.addLine("FULL. let go and hold again to keep going, triangle (Y) clears the count");
        telemetry.addData("Sensor", "%.1f cm  %s", balls.getDistanceCm(), balls.seesBall() ? "BALL" : "no ball");
        telemetry.addData("Intake speed (dpad L/R)", "%.1f  running %.1f", intakePower, intake.getPower());
        telemetry.addData("Transfer speed (dpad U/D)", "%.1f  running %.1f", transferPower, transfer.getPower());
        telemetry.addData("Roll forward (square/circle)", "%.2f", rollPower);
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    private void showMissing() {
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR, WONT DRIVE: check the config names");
        if (!intake.isConnected()) telemetry.addLine("NO INTAKE MOTOR: add " + Constants.INTAKE_MOTOR_NAME + " to the config");
        if (!transfer.isConnected()) telemetry.addLine("NO TRANSFER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");
        if (!balls.isConnected()) telemetry.addLine("NO BALL SENSOR, WONT STOP AT 4: add " + Constants.BALL_DISTANCE_NAME + " to the config");
    }

    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        transfer.stop();
    }
}
