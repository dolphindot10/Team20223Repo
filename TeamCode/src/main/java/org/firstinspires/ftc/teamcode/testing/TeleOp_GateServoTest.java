package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

@TeleOp(name = "GateServoTest", group = "Testing")
public class TeleOp_GateServoTest extends OpMode {
    private static final double SMALL_STEP = 0.002;
    private static final double BIG_STEP = 0.01;

    private final GateSubsystem[] gates = {
            new GateSubsystem(Constants.GATE_1_SERVO_NAME),
            new GateSubsystem(Constants.GATE_2_SERVO_NAME),
            new GateSubsystem(Constants.POLLEN_TURRET_NAME),
            new GateSubsystem(Constants.NECTAR_TURRET_NAME),
            new GateSubsystem(Constants.RAMP_LEFT_SERVO_NAME),
            new GateSubsystem(Constants.RAMP_RIGHT_SERVO_NAME)};

    private final String[] labels = {"Gate 1", "Gate 2", "Pollen turret", "Nectar turret", "Ramp left", "Ramp right"};

    private final String[] warnings = {
            "ARM OFF THE SERVO FIRST, then X. it can spin a few turns",
            "hands and wires clear, then X. the turret will swing",
            "UNPLUG THE OTHER RAMP SERVO, ARM OFF THIS ONE, then X"};
    private final String[] saved = {"closed %s   open %s", "straight %s   left 90 %s", "up %s   down %s"};

    private final double[] closed = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] open = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    private int pick = 0;

    private boolean lastUp, lastDown, lastLeft, lastRight, lastY, lastA, lastX, lastB, lastLT, lastRT;

    private long lastLoopNs = 0;

    @Override
    public void init() {
        for (GateSubsystem gate : gates) gate.init(hardwareMap);

        telemetry.addLine("TAKE THE ARM OFF THE SERVO before the first X press");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean lt = gamepad1.left_trigger > 0.5;
        boolean rt = gamepad1.right_trigger > 0.5;

        if (gamepad1.dpad_left && !lastLeft) pick = Math.max(0, pick - 1);
        if (gamepad1.dpad_right && !lastRight) pick = Math.min(gates.length - 1, pick + 1);

        GateSubsystem gate = gates[pick];

        if (gamepad1.x && !lastX) gate.setPosition(0.5);
        if (gamepad1.b && !lastB) gate.off();

        if (gate.isOn()) {
            double step = 0;
            if (gamepad1.dpad_up && !lastUp) step = SMALL_STEP;
            if (gamepad1.dpad_down && !lastDown) step = -SMALL_STEP;
            if (gamepad1.y && !lastY) step = BIG_STEP;
            if (gamepad1.a && !lastA) step = -BIG_STEP;
            if (step != 0) gate.setPosition(gate.getPosition() + step);

            if (gamepad1.left_bumper) closed[pick] = gate.getPosition();
            if (gamepad1.right_bumper) open[pick] = gate.getPosition();

            if (lt && !lastLT && !Double.isNaN(closed[pick])) gate.setPosition(closed[pick]);
            if (rt && !lastRT && !Double.isNaN(open[pick])) gate.setPosition(open[pick]);
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastB = gamepad1.b;
        lastLT = lt;
        lastRT = rt;

        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        telemetry.addData("PICKED (dpad L/R)", "%s  %s", labels[pick], gate.getName());
        if (!gate.isConnected()) {
            telemetry.addLine("NOT IN THE CONFIG: add " + gate.getName());
        } else if (!gate.isOn()) {
            telemetry.addLine("OFF. " + warnings[pick / 2]);
        } else {
            telemetry.addData("POSITION", "%.3f", gate.getPosition());
        }
        for (int i = 0; i < gates.length; i++) {
            telemetry.addData(labels[i], saved[i / 2], show(closed[i]), show(open[i]));
        }
        telemetry.addLine("X = middle   B = off");
        telemetry.addLine("dpad U/D = small step   Y/A = big step");
        telemetry.addLine("LB = save closed / straight / up   RB = save open / left 90 / down");
        telemetry.addLine("LT = go to closed / straight / up   RT = go to open / left 90 / down");
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    private String show(double p) {
        return Double.isNaN(p) ? "not saved" : String.format("%.3f", p);
    }

    @Override
    public void stop() {
        for (GateSubsystem gate : gates) gate.off();
    }
}
