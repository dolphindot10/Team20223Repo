package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// find which rpm shoots well
// A = flywheel on/off
// dpad up/down = rpm +100/-100, dpad right/left = +25/-25
// hold right trigger = indexer feeds a ball in
@TeleOp(name = "TeleOp_FlywheelTest", group = "Testing")
public class TeleOp_FlywheelTest extends OpMode {

    private final FlywheelSubsystem flywheel = new FlywheelSubsystem();
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    private double targetRpm = Constants.FLYWHEEL_START_RPM;
    private boolean on = false;

    // last loops buttons so one press = one change
    private boolean lastA, lastUp, lastDown, lastLeft, lastRight;

    private long lastLoopNs = 0;

    @Override
    public void init() {
        // read the whole hub at once, way faster loops
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        flywheel.init(hardwareMap);
        indexer.init(hardwareMap);
    }

    @Override
    public void loop() {
        //BUTTONS
        if (gamepad1.a && !lastA) on = !on;
        if (gamepad1.dpad_up && !lastUp) targetRpm += 100;
        if (gamepad1.dpad_down && !lastDown) targetRpm -= 100;
        if (gamepad1.dpad_right && !lastRight) targetRpm += 25;
        if (gamepad1.dpad_left && !lastLeft) targetRpm -= 25;

        lastA = gamepad1.a;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // stay between 0 and the max
        targetRpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, targetRpm));

        //FLYWHEEL
        if (on) {
            flywheel.setRpm(targetRpm);
        } else {
            flywheel.stop();
        }

        //INDEXER
        if (gamepad1.right_trigger > 0.5) {
            indexer.setPower(Constants.INDEXER_START_POWER);
        } else {
            indexer.stop();
        }

        //SCREEN
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!flywheel.isConnected()) telemetry.addLine("NO FLYWHEEL MOTOR: add " + Constants.FLYWHEEL_MOTOR_NAME + " to the config");
        if (!indexer.isConnected()) telemetry.addLine("NO INDEXER MOTOR: add " + Constants.INDEXER_MOTOR_NAME + " to the config");
        telemetry.addData("Flywheel", on ? "ON" : "off (press A)");
        telemetry.addData("Target RPM", "%.0f", targetRpm);
        telemetry.addData("Actual RPM", "%.0f", flywheel.getRpm());
        telemetry.addData("Difference", "%.0f", flywheel.getRpm() - (on ? targetRpm : 0));
        telemetry.addData("Indexer", gamepad1.right_trigger > 0.5 ? "FEEDING" : "stopped");
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel.stop();
        indexer.stop();
    }
}
