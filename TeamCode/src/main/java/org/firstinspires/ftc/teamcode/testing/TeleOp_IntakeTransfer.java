package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.BallCounterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;

// test for intake + transfer (the indexer) + driving
@TeleOp(name = "IntakeTransfer", group = "Testing")
public class TeleOp_IntakeTransfer extends OpMode {
    // the 4 parts this test uses
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final IndexerSubsystem transfer = new IndexerSubsystem();
    private final BallCounterSubsystem balls = new BallCounterSubsystem();

    // speeds you can change with the dpad while it runs
    private double intakePower = Constants.INTAKE_START_POWER;
    private double transferPower = Constants.INDEXER_START_POWER;
    private double rollPower = Constants.INTAKE_DRIVE_POWER;

    // what each button was last loop, so one press counts once
    private boolean lastUp, lastDown, lastLeft, lastRight, lastX, lastB, lastFull;

    // for the loop time
    private long lastLoopNs = 0;

    // runs once on INIT
    @Override
    public void init() {
        // faster sensor reading
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find all the hardware
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        transfer.init(hardwareMap);
        balls.init(hardwareMap);
    }

    // runs over and over between INIT and START
    @Override
    public void init_loop() {
        // shows problems before the match even starts, so you can fix the config
        showMissing();
        telemetry.addLine("R2 both   R1 intake   L1 transfer   L2 both backwards");
        telemetry.addLine("IT DRIVES FORWARD BY ITSELF WHILE INTAKING");
        telemetry.update();
    }

    // runs over and over after START
    @Override
    public void loop() {
        // check the ball sensor first
        // give it the power so it knows if balls go in or out
        balls.update(intake.getPower());

        // triangle = count back to 0
        if (gamepad1.y) balls.setCount(0);

        // pressed now but not last loop = a new press. += adds to the number
        // without the last check, holding it for 1 second would add 0.1 about 50 times
        if (gamepad1.dpad_up && !lastUp) transferPower += 0.1;
        if (gamepad1.dpad_down && !lastDown) transferPower -= 0.1;
        if (gamepad1.dpad_right && !lastRight) intakePower += 0.1;
        if (gamepad1.dpad_left && !lastLeft) intakePower -= 0.1;

        // circle and square change how fast it rolls forward
        if (gamepad1.b && !lastB) rollPower += 0.05;
        if (gamepad1.x && !lastX) rollPower -= 0.05;

        // remember the buttons for the next loop
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // keep the speeds from 0 to 1
        // inside first: Math.min stops it at 1. then Math.max stops it at 0
        intakePower = Math.max(0, Math.min(1, intakePower));
        transferPower = Math.max(0, Math.min(1, transferPower));
        // rolling never goes over 0.5, so it cant take off
        rollPower = Math.max(0, Math.min(0.5, rollPower));

        // triggers go from 0 to 1, so past half = pressed
        boolean both = gamepad1.right_trigger > 0.5;
        boolean backwards = gamepad1.left_trigger > 0.5;
        boolean full = balls.isFull();
        // R2 or R1 means intake. false at 4 until they let go and hold again
        // || means or
        boolean canIntake = balls.canIntake(both || gamepad1.right_bumper);

        // L2 spits everything out
        // minus power = the motor turns the other way
        if (backwards) {
            intake.setPower(-intakePower);
            transfer.setPower(-transferPower);
        } else {
            // intake and transfer each run only if their button is held
            intake.setPower(canIntake ? intakePower : 0);
            // L1 or R2 runs the transfer. it keeps going even at 4 balls
            transfer.setPower(both || gamepad1.left_bumper ? transferPower : 0);
        }

        // sticks, same as MecanumDrive
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);
        // intaking and not pushing forward or back = roll forward slowly by itself
        if (intake.getPower() > 0 && forward == 0) forward = rollPower;
        // move the robot
        drive.drive(forward, strafe, rotate, 1.0);

        // just hit 4, shake the controller
        // only once, not every loop
        if (full && !lastFull) gamepad1.rumble(1.0, 1.0, Constants.FULL_RUMBLE_MS);
        lastFull = full;

        // loop time
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // the rest is just words on the screen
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

    // says which parts are not in the config
    // made into its own method because init and loop both need it
    private void showMissing() {
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR, WONT DRIVE: check the config names");
        if (!intake.isConnected()) telemetry.addLine("NO INTAKE MOTOR: add " + Constants.INTAKE_MOTOR_NAME + " to the config");
        if (!transfer.isConnected()) telemetry.addLine("NO TRANSFER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");
        if (!balls.isConnected()) telemetry.addLine("NO BALL SENSOR, WONT STOP AT 4: add " + Constants.BALL_DISTANCE_NAME + " to the config");
    }

    // tiny stick numbers count as 0
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // runs once on STOP, everything off
    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        transfer.stop();
    }
}
