package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// test for only the indexer motor
@TeleOp(name = "TeleOp_IndexerTest", group = "Testing")
public class TeleOp_IndexerTest extends OpMode {
    // the indexer
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    // how fast, change it with the dpad
    private double power = Constants.INDEXER_START_POWER;

    // buttons from the last loop
    private boolean lastUp, lastDown;

    private long lastLoopNs = 0;

    // runs once on INIT
    @Override
    public void init() {
        // faster sensor reading
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find the motor
        indexer.init(hardwareMap);
    }

    // runs over and over after START
    @Override
    public void loop() {
        // up = faster, down = slower
        if (gamepad1.dpad_up && !lastUp) power += 0.1;
        if (gamepad1.dpad_down && !lastDown) power -= 0.1;

        // remember the buttons, so one press counts once
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // keep it from 0 to 1
        power = Math.max(0, Math.min(1, power));

        // R2 = up, L2 = down, nothing = off
        if (gamepad1.right_trigger > 0.5) {
            indexer.setPower(power);
        } else if (gamepad1.left_trigger > 0.5) {
            // minus = the other way
            indexer.setPower(-power);
        } else {
            indexer.stop();
        }

        // loop time
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // words on the screen
        if (!indexer.isConnected()) telemetry.addLine("NO INDEXER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");

        telemetry.addData("Power", "%.1f", power);
        telemetry.addData("Running", "%.1f", indexer.getPower());
        telemetry.addData("Actual RPM", "%.0f", indexer.getRpm());
        telemetry.addData("Loop ms", "%.1f", loopMs);

        telemetry.update();
    }

    // runs once on STOP
    @Override
    public void stop() {
        indexer.stop();
    }
}
