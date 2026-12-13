package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// check the indexer direction and find a good speed
// hold right trigger = forward, hold left trigger = backward
// dpad up/down = power +0.1/-0.1
@TeleOp(name = "TeleOp_IndexerTest", group = "Testing")
public class TeleOp_IndexerTest extends OpMode {

    private final IndexerSubsystem indexer = new IndexerSubsystem();

    private double power = Constants.INDEXER_START_POWER;

    // last loops buttons so one press = one change
    private boolean lastUp, lastDown;

    private long lastLoopNs = 0;

    @Override
    public void init() {
        // read the whole hub at once, way faster loops
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        indexer.init(hardwareMap);
    }

    @Override
    public void loop() {
        //BUTTONS
        if (gamepad1.dpad_up && !lastUp) power += 0.1;
        if (gamepad1.dpad_down && !lastDown) power -= 0.1;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // stay between 0 and 1, the triggers pick the direction
        power = Math.max(0, Math.min(1, power));

        //INDEXER
        if (gamepad1.right_trigger > 0.5) {
            indexer.setPower(power);
        } else if (gamepad1.left_trigger > 0.5) {
            indexer.setPower(-power);
        } else {
            indexer.stop();
        }

        //SCREEN
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!indexer.isConnected()) telemetry.addLine("NO INDEXER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");
        telemetry.addData("Power", "%.1f", power);
        telemetry.addData("Running", "%.1f", indexer.getPower());
        telemetry.addData("Actual RPM", "%.0f", indexer.getRpm());
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    @Override
    public void stop() {
        indexer.stop();
    }
}
