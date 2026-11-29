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
        spindexer.testSpin(mode, command);

        show(command);
    }

    private void show(double command) {
        telemetry.addData(Constants.SPINDEXER_SERVO_1_NAME, spindexer.hasServo1() ? "found" : "MISSING");
        telemetry.addData(Constants.SPINDEXER_SERVO_2_NAME, spindexer.hasServo2() ? "found" : "MISSING");
        telemetry.addData("Running (triangle)", mode == 0 ? "BOTH" : "servo " + mode + " only");
        telemetry.addData("Servo 2 (square)", spindexer.isServo2Reversed() ? "REVERSED" : "forward");
        telemetry.addData("Power (dpad up/down)", "%.1f", power);
        telemetry.addData("Sending", "%.1f  (hold dpad left/right)", command);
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
