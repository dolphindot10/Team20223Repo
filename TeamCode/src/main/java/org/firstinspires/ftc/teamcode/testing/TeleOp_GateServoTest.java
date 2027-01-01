package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// use this to find the servo numbers for the gates, turrets and flower ramp
@TeleOp(name = "GateServoTest", group = "Testing")
public class TeleOp_GateServoTest extends OpMode {
    // how much each press moves it
    // servo numbers go 0 to 1, so 0.002 is tiny
    private static final double SMALL_STEP = 0.002;
    private static final double BIG_STEP = 0.01;

    // all 6 servos. GateSubsystem is just one servo so it works for all of them
    private final GateSubsystem[] gates = {
            new GateSubsystem(Constants.GATE_1_SERVO_NAME),
            new GateSubsystem(Constants.GATE_2_SERVO_NAME),
            new GateSubsystem(Constants.POLLEN_TURRET_NAME),
            new GateSubsystem(Constants.NECTAR_TURRET_NAME),
            new GateSubsystem(Constants.RAMP_LEFT_SERVO_NAME),
            new GateSubsystem(Constants.RAMP_RIGHT_SERVO_NAME)};

    // names for the screen, same order as the servos
    private final String[] labels = {"Gate 1", "Gate 2", "Pollen turret", "Nectar turret", "Ramp left", "Ramp right"};

    // one warning for gates, one for turrets, one for the ramp
    private final String[] warnings = {
            "ARM OFF THE SERVO FIRST, then X. it can spin a few turns",
            "hands and wires clear, then X. the turret will swing",
            "UNPLUG THE OTHER RAMP SERVO, ARM OFF THIS ONE, then X"};
    // what the two saved numbers are called for each kind
    private final String[] saved = {"closed %s   open %s", "straight %s   left 90 %s", "up %s   down %s"};

    // the numbers you saved. NaN = not saved yet
    // one spot in the list for each servo, same order as above
    private final double[] closed = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] open = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    // which servo we are moving. 0 is the first one
    private int pick = 0;

    // buttons from the last loop
    private boolean lastUp, lastDown, lastLeft, lastRight, lastY, lastA, lastX, lastB, lastLT, lastRT;

    private long lastLoopNs = 0;

    // runs once on INIT. nothing moves yet
    @Override
    public void init() {
        // : means "each one in". so init every servo in the list
        for (GateSubsystem gate : gates) gate.init(hardwareMap);

        telemetry.addLine("TAKE THE ARM OFF THE SERVO before the first X press");
        telemetry.update();
    }

    // runs over and over after START
    @Override
    public void loop() {
        // triggers as buttons
        boolean lt = gamepad1.left_trigger > 0.5;
        boolean rt = gamepad1.right_trigger > 0.5;

        // dpad left / right picks a servo
        // stops at the first and the last one
        if (gamepad1.dpad_left && !lastLeft) pick = Math.max(0, pick - 1);
        if (gamepad1.dpad_right && !lastRight) pick = Math.min(gates.length - 1, pick + 1);

        // the one we picked
        GateSubsystem gate = gates[pick];

        // square = go to the middle. the steps dont work until you press this
        if (gamepad1.x && !lastX) gate.setPosition(0.5);
        // circle = off
        if (gamepad1.b && !lastB) gate.off();

        // only if its on
        if (gate.isOn()) {
            // 0 = dont move
            double step = 0;
            // small steps on the dpad, big steps on triangle and cross
            if (gamepad1.dpad_up && !lastUp) step = SMALL_STEP;
            if (gamepad1.dpad_down && !lastDown) step = -SMALL_STEP;
            if (gamepad1.y && !lastY) step = BIG_STEP;
            if (gamepad1.a && !lastA) step = -BIG_STEP;
            // move it from where it is
            if (step != 0) gate.setPosition(gate.getPosition() + step);

            // L1 and R1 save the spot its at
            // closed is also straight (turrets) and up (ramp)
            // open is also left 90 (turrets) and down (ramp)
            if (gamepad1.left_bumper) closed[pick] = gate.getPosition();
            if (gamepad1.right_bumper) open[pick] = gate.getPosition();

            // L2 and R2 go back to the saved spots
            // only if you saved one. ! isNaN = its a real number
            if (lt && !lastLT && !Double.isNaN(closed[pick])) gate.setPosition(closed[pick]);
            if (rt && !lastRT && !Double.isNaN(open[pick])) gate.setPosition(open[pick]);
        }

        // remember the buttons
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

        // loop time
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // words on the screen. write down the numbers it shows
        telemetry.addData("PICKED (dpad L/R)", "%s  %s", labels[pick], gate.getName());
        if (!gate.isConnected()) {
            telemetry.addLine("NOT IN THE CONFIG: add " + gate.getName());
        } else if (!gate.isOn()) {
            // pick / 2: servos 0 and 1 are gates, 2 and 3 turrets, 4 and 5 ramp
            telemetry.addLine("OFF. " + warnings[pick / 2]);
        } else {
            telemetry.addData("POSITION", "%.3f", gate.getPosition());
        }
        // shows all 6 servos. i / 2 picks the words, whole numbers drop the .5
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

    // number with 3 decimals, or not saved
    private String show(double p) {
        // %.3f = 3 decimals, like 0.412
        return Double.isNaN(p) ? "not saved" : String.format("%.3f", p);
    }

    // runs once on STOP, all servos off
    @Override
    public void stop() {
        for (GateSubsystem gate : gates) gate.off();
    }
}
