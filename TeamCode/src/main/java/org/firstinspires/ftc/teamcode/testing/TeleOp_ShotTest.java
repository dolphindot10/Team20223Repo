package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LookupTable;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

@TeleOp(name = "ShotTest", group = "Testing")
public class TeleOp_ShotTest extends OpMode {
    private final FlywheelSubsystem pollenWheel = new FlywheelSubsystem(Constants.POLLEN_FLYWHEEL_NAME, Constants.POLLEN_FLYWHEEL_REVERSED);
    private final FlywheelSubsystem nectarWheel = new FlywheelSubsystem(Constants.NECTAR_FLYWHEEL_NAME, Constants.NECTAR_FLYWHEEL_REVERSED);
    private final TurretSubsystem pollenTurret = new TurretSubsystem(Constants.POLLEN_TURRET_NAME, Constants.POLLEN_TURRET_STRAIGHT, Constants.POLLEN_TURRET_LEFT_90);
    private final TurretSubsystem nectarTurret = new TurretSubsystem(Constants.NECTAR_TURRET_NAME, Constants.NECTAR_TURRET_STRAIGHT, Constants.NECTAR_TURRET_LEFT_90);
    private final GateSubsystem pollenGate = new GateSubsystem(Constants.GATE_1_SERVO_NAME);
    private final GateSubsystem nectarGate = new GateSubsystem(Constants.GATE_2_SERVO_NAME);
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    private final LookupTable pollenTable = new LookupTable(Constants.POLLEN_TABLE_IN, Constants.POLLEN_TABLE_RPM);
    private final LookupTable nectarTable = new LookupTable(Constants.NECTAR_TABLE_IN, Constants.NECTAR_TABLE_RPM);

    private boolean nectar = false;
    private boolean on = false;
    private double distance = 50;
    private double rpm;
    private int made = 0, missed = 0;
    private String saved = "nothing yet";

    private boolean lastA, lastX, lastB, lastY, lastUp, lastDown, lastLeft, lastRight;
    private long lastLoopNs = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        pollenWheel.init(hardwareMap);
        nectarWheel.init(hardwareMap);
        pollenTurret.init(hardwareMap);
        nectarTurret.init(hardwareMap);
        pollenGate.init(hardwareMap);
        nectarGate.init(hardwareMap);
        indexer.init(hardwareMap);

        useTable();
    }

    @Override
    public void loop() {
        if (gamepad1.left_bumper && nectar) pick(false);
        if (gamepad1.right_bumper && !nectar) pick(true);

        if (gamepad1.dpad_right && !lastRight) moveTo(distance + 5);
        if (gamepad1.dpad_left && !lastLeft) moveTo(distance - 5);
        if (gamepad1.dpad_up && !lastUp) changeRpm(25);
        if (gamepad1.dpad_down && !lastDown) changeRpm(-25);

        if (gamepad1.a && !lastA) on = !on;
        if (gamepad1.x && !lastX) made++;
        if (gamepad1.b && !lastB) missed++;
        if (gamepad1.y && !lastY) save();

        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastB = gamepad1.b;
        lastY = gamepad1.y;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        if (on) {
            wheel().setRpm(rpm);
            (nectar ? nectarTurret : pollenTurret).aim(0);
        } else {
            wheel().stop();
        }

        boolean feed = on && gamepad1.right_trigger > 0.5;
        pollenGate.setPosition(feed && !nectar ? Constants.GATE_1_OPEN : Constants.GATE_1_CLOSED);
        nectarGate.setPosition(feed && nectar ? Constants.GATE_2_OPEN : Constants.GATE_2_CLOSED);
        indexer.setPower(feed ? Constants.INDEXER_FIRE_POWER : 0);

        showTelemetry();
    }

    private FlywheelSubsystem wheel() {
        return nectar ? nectarWheel : pollenWheel;
    }

    private double tableRpm() {
        return (nectar ? nectarTable : pollenTable).get(distance);
    }

    private void useTable() {
        rpm = tableRpm() * (nectar ? Constants.NECTAR_RPM_SCALE : Constants.POLLEN_RPM_SCALE);
        made = 0;
        missed = 0;
    }

    private void pick(boolean nextIsNectar) {
        wheel().stop();
        on = false;
        nectar = nextIsNectar;
        useTable();
    }

    private void moveTo(double inches) {
        distance = Math.max(35, Math.min(65, inches));
        useTable();
    }

    private void changeRpm(double amount) {
        rpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, rpm + amount));
        made = 0;
        missed = 0;
    }

    private void save() {
        if (made + missed == 0) {
            saved = "NO SHOTS COUNTED, press square or circle first";
            return;
        }

        String row = String.format("%s,%.0f,%.0f,%d,%d,%.3f,%.1f", nectar ? "nectar" : "pollen",
                distance, rpm, made, missed, rpm / tableRpm(), battery());
        File file = file();
        boolean isNew = !file.exists();

        try (FileWriter out = new FileWriter(file, true)) {
            if (isNew) out.write("ball,distance_in,rpm,made,missed,scale,battery\n");
            out.write(row + "\n");
            saved = row;
            made = 0;
            missed = 0;
        } catch (IOException e) {
            saved = "COULDNT SAVE, write it down: " + row;
        }
    }

    protected File file() {
        return new File(AppUtil.FIRST_FOLDER, "shot_test.csv");
    }

    private double battery() {
        double volts = 0;
        for (VoltageSensor sensor : hardwareMap.getAll(VoltageSensor.class)) {
            volts = Math.max(volts, sensor.getVoltage());
        }
        return volts;
    }

    private void showTelemetry() {
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!wheel().isConnected()) telemetry.addLine("NO MOTOR " + wheel().getName());
        telemetry.addData("Ball (L1 pollen, R1 nectar)", nectar ? "NECTAR" : "POLLEN");
        telemetry.addData("Distance (dpad L/R)", "%.0f in", distance);
        telemetry.addData("Tape: turret middle to under the front edge", "%.1f in", distance - Constants.HIVE_EDGE_IN);
        telemetry.addData("Flywheel (cross)", on ? "ON, hold R2 to feed" : "off");
        telemetry.addData("Rpm (dpad U/D)", "%.0f, want %.0f", wheel().getRpm(), rpm);
        telemetry.addData("Made (square) / missed (circle)", "%d / %d", made, missed);
        telemetry.addData("SCALE at this rpm", "%.3f", rpm / tableRpm());
        telemetry.addData("Saved (triangle)", saved);
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    @Override
    public void stop() {
        pollenWheel.stop();
        nectarWheel.stop();
        indexer.stop();
        pollenTurret.off();
        nectarTurret.off();
        pollenGate.off();
        nectarGate.off();
    }
}
