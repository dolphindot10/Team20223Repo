package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

@TeleOp(name = "TurretTest", group = "Testing")
public class TeleOp_TurretTest extends OpMode {
    private static final boolean POLLEN_BACKWARDS = false;
    private static final boolean NECTAR_BACKWARDS = false;
    private static final double MIDDLE = 0.5;
    private static final double MAX_TURN = 0.5;
    private static final double TURN_PER_SEC = 0.15;
    private static final double DEG_PER_NUMBER = 245.5;

    private final GateSubsystem pollen = new GateSubsystem(Constants.POLLEN_TURRET_NAME);
    private final GateSubsystem nectar = new GateSubsystem(Constants.NECTAR_TURRET_NAME);

    private double pollenTurn = 0;
    private double nectarTurn = 0;
    private boolean pickedNectar = false;
    private boolean on = false;
    private boolean lastB = false;
    private long lastLoopNs = 0;

    @Override
    public void init() {
        pollen.init(hardwareMap);
        nectar.init(hardwareMap);
        showMissing();
        telemetry.addLine("hands and wires clear. after START press square, both turrets go to the middle");
        telemetry.update();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double seconds = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e9;
        lastLoopNs = now;

        if (gamepad1.b && !lastB) pickedNectar = !pickedNectar;
        lastB = gamepad1.b;

        if (gamepad1.x) {
            on = true;
            pollenTurn = 0;
            nectarTurn = 0;
        }
        if (gamepad1.a) on = false;

        double one = deadband(gamepad1.left_stick_x) * TURN_PER_SEC * seconds;
        double both = deadband(gamepad1.right_stick_x) * TURN_PER_SEC * seconds;

        if (on) {
            if (pickedNectar) {
                nectarTurn = limit(nectarTurn + one + both);
                if (both != 0) pollenTurn = nectarTurn;
            } else {
                pollenTurn = limit(pollenTurn + one + both);
                if (both != 0) nectarTurn = pollenTurn;
            }
            pollen.setPosition(POLLEN_BACKWARDS ? MIDDLE - pollenTurn : MIDDLE + pollenTurn);
            nectar.setPosition(NECTAR_BACKWARDS ? MIDDLE - nectarTurn : MIDDLE + nectarTurn);
        } else {
            pollen.off();
            nectar.off();
        }

        showMissing();
        telemetry.addLine(on ? "ON" : "OFF, press square (both go to the middle)");
        telemetry.addData("Left stick moves", pickedNectar ? "NECTAR" : "POLLEN");
        telemetry.addData("Pollen number", "%.3f  about %.0f deg", pollen.getPosition(), pollenTurn * DEG_PER_NUMBER);
        telemetry.addData("Nectar number", "%.3f  about %.0f deg", nectar.getPosition(), nectarTurn * DEG_PER_NUMBER);
        telemetry.addLine("right stick = both   left stick = one   circle = switch");
        telemetry.addLine("square = middle   cross = off");
        telemetry.addData("Loop ms", "%.1f", seconds * 1000);
        telemetry.update();
    }

    private void showMissing() {
        if (!pollen.isConnected()) telemetry.addLine("NOT IN THE CONFIG: add " + pollen.getName());
        if (!nectar.isConnected()) telemetry.addLine("NOT IN THE CONFIG: add " + nectar.getName());
    }

    private double limit(double turn) {
        return Math.max(-MAX_TURN, Math.min(MAX_TURN, turn));
    }

    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    @Override
    public void stop() {
        pollen.off();
        nectar.off();
    }
}
