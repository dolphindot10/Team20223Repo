package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;

// test for driving + intake + indexer + gates together. no shooting and no ball counting
@TeleOp(name = "RobotTest", group = "Testing")
public class TeleOp_RobotTest extends OpMode {
    // the parts this test uses
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final IndexerSubsystem indexer = new IndexerSubsystem();
    private final GateSubsystem gate1 = new GateSubsystem(Constants.GATE_1_SERVO_NAME);
    private final GateSubsystem gate2 = new GateSubsystem(Constants.GATE_2_SERVO_NAME);

    // speeds, change them with the dpad
    private double intakePower = Constants.INTAKE_START_POWER;
    private double indexerPower = Constants.INDEXER_START_POWER;

    // are the gates open
    private boolean gate1Open = false;
    private boolean gate2Open = false;

    // buttons from the last loop
    private boolean lastUp, lastDown, lastLeft, lastRight, lastX, lastY;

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
        indexer.init(hardwareMap);
        gate1.init(hardwareMap);
        gate2.init(hardwareMap);
    }

    // runs over and over after START
    @Override
    public void loop() {
        // driving, same as MecanumDrive
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);
        // R1 = slow
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
        drive.drive(forward, strafe, rotate, speed);

        // up / down = indexer speed, right / left = intake speed
        // && !lastUp = one press counts once
        if (gamepad1.dpad_up && !lastUp) indexerPower += 0.1;
        if (gamepad1.dpad_down && !lastDown) indexerPower -= 0.1;
        if (gamepad1.dpad_right && !lastRight) intakePower += 0.1;
        if (gamepad1.dpad_left && !lastLeft) intakePower -= 0.1;

        // remember the buttons for the next loop
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // square = gate 1 open / closed
        if (gamepad1.x && !lastX) {
            // flip it, then go to that spot. if the number is still NaN it doesnt move
            gate1Open = !gate1Open;
            gate1.setPosition(gate1Open ? Constants.GATE_1_OPEN : Constants.GATE_1_CLOSED);
        }
        // triangle = gate 2 open / closed
        if (gamepad1.y && !lastY) {
            gate2Open = !gate2Open;
            gate2.setPosition(gate2Open ? Constants.GATE_2_OPEN : Constants.GATE_2_CLOSED);
        }

        // remember these too
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        // keep speeds from 0 to 1
        intakePower = Math.max(0, Math.min(1, intakePower));
        indexerPower = Math.max(0, Math.min(1, indexerPower));

        // R2 = intake in, L2 = out
        if (gamepad1.right_trigger > 0.5) {
            intake.setPower(intakePower);
        } else if (gamepad1.left_trigger > 0.5) {
            // minus = the other way
            intake.setPower(-intakePower);
        } else {
            intake.stop();
        }

        // cross = indexer up, circle = down
        if (gamepad1.a) {
            indexer.setPower(indexerPower);
        } else if (gamepad1.b) {
            indexer.setPower(-indexerPower);
        } else {
            indexer.stop();
        }

        // loop time
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // words on the screen
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR: check the config names");
        if (!intake.isConnected()) telemetry.addLine("NO INTAKE MOTOR: add " + Constants.INTAKE_MOTOR_NAME + " to the config");
        if (!indexer.isConnected()) telemetry.addLine("NO INDEXER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");

        telemetry.addData("Drive", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, rotate);
        telemetry.addData("Slow (RB)", gamepad1.right_bumper ? "ON" : "off");
        telemetry.addData("Intake (RT in, LT out)", "%.1f  running %.1f", intakePower, intake.getPower());
        telemetry.addData("Indexer (A up, B down)", "%.1f  running %.1f", indexerPower, indexer.getPower());
        telemetry.addData("Gate 1 (X)", gateText(gate1, gate1Open));
        telemetry.addData("Gate 2 (Y)", gateText(gate2, gate2Open));
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    // what to show for a gate
    private String gateText(GateSubsystem gate, boolean open) {
        if (!gate.isConnected()) return "not in the config";
        if (!gate.isOn()) return "off";
        return open ? "OPEN" : "CLOSED";
    }

    // tiny stick numbers count as 0
    // deadband = the small zone around the middle of the stick that we ignore
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // runs once on STOP, everything off
    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        indexer.stop();
        gate1.off();
        gate2.off();
    }
}
