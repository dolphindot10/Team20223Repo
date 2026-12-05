package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// figure out why the spindexer wont move
// hold dpad left/right = spin
// triangle = both / servo 1 only / servo 2 only
// square = flip servo 2 direction
// dpad up/down = power +/-0.1
// cross = next spot lined up with the transfer (axon wire)
@TeleOp(name = "TeleOp_SpindexerTest", group = "Testing")
public class TeleOp_SpindexerTest extends OpMode {

    SpindexerSubsystem spindexer = new SpindexerSubsystem();

    int mode = 0; // 0 = both, 1 = only servo 1, 2 = only servo 2
    double power = Constants.SPINDEXER_POWER;

    // last loop's buttons so one press = one step
    boolean lastTriangle = false;
    boolean lastSquare = false;
    boolean lastUp = false;
    boolean lastDown = false;
    boolean lastCross = false;
    double lastCommand = 0;

    @Override
    public void init() {
        spindexer.init(hardwareMap);
        show(0);
    }

    @Override
    public void init_loop() {
        show(0);
    }

    @Override
    public void loop() {
        if (gamepad1.triangle && !lastTriangle) mode = (mode + 1) % 3;
        if (gamepad1.square && !lastSquare) spindexer.flipServo2();
        if (gamepad1.dpad_up && !lastUp) power = Math.min(1.0, power + 0.1);
        if (gamepad1.dpad_down && !lastDown) power = Math.max(0.1, power - 0.1);
        lastTriangle = gamepad1.triangle;
        lastSquare = gamepad1.square;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        double command = 0;
        if (gamepad1.dpad_right) command = power;
        if (gamepad1.dpad_left) command = -power;
        if (command != 0 || lastCommand != 0) spindexer.testSpin(mode, command);
        lastCommand = command;
        if (gamepad1.cross && !lastCross) {
            spindexer.step(1);
        }
        lastCross = gamepad1.cross;
        spindexer.update();

        show(command);
    }

    private void show(double command) {
        telemetry.addData(Constants.SPINDEXER_SERVO_1_NAME, spindexer.hasServo1() ? "found" : "MISSING");
        telemetry.addData(Constants.SPINDEXER_SERVO_2_NAME, spindexer.hasServo2() ? "found" : "MISSING");
        telemetry.addData("Running (triangle)", mode == 0 ? "BOTH" : "servo " + mode + " only");
        telemetry.addData("Servo 2 (square)", spindexer.isServo2Reversed() ? "REVERSED" : "forward");
        telemetry.addData("Power (dpad up/down)", "%.1f", power);
        telemetry.addData("Sending", "%.1f  (hold dpad left/right)", command);
        telemetry.addData("Servo angle", "%.1f  (copy into SPINDEXER_ALIGN_DEG when lined up)", spindexer.getServoAngle());
        telemetry.addData("Position (slots)", "%.2f  (spin right = goes up)", spindexer.getPosition());
        telemetry.addData("Axon wire (cross = 1 slot)", spindexer.hasPosition() ? "ok"
                : spindexer.getProblem() != null ? spindexer.getProblem() : "NOT IN CONFIG");
        telemetry.addData("Analog 0 / 2 volts", "%.2f / %.2f", spindexer.getAnalog0(), spindexer.getAnalog2());
        if (mode == 0 && !(spindexer.hasServo1() && spindexer.hasServo2())) {
            telemetry.addLine("BOTH mode needs both servos in the config");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        spindexer.stop();
    }
}
