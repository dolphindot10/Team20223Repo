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

// use this to find POLLEN_RPM_SCALE and NECTAR_RPM_SCALE. doesnt drive, one shooter at a time
@TeleOp(name = "ShotTest", group = "Testing")
public class TeleOp_ShotTest extends OpMode {
    // both shooters and the indexer
    private final FlywheelSubsystem pollenWheel = new FlywheelSubsystem(Constants.POLLEN_FLYWHEEL_NAME, Constants.POLLEN_FLYWHEEL_REVERSED);
    private final FlywheelSubsystem nectarWheel = new FlywheelSubsystem(Constants.NECTAR_FLYWHEEL_NAME, Constants.NECTAR_FLYWHEEL_REVERSED);
    private final TurretSubsystem pollenTurret = new TurretSubsystem(Constants.POLLEN_TURRET_NAME, Constants.POLLEN_TURRET_STRAIGHT, Constants.POLLEN_TURRET_LEFT_90);
    private final TurretSubsystem nectarTurret = new TurretSubsystem(Constants.NECTAR_TURRET_NAME, Constants.NECTAR_TURRET_STRAIGHT, Constants.NECTAR_TURRET_LEFT_90);
    private final GateSubsystem pollenGate = new GateSubsystem(Constants.GATE_1_SERVO_NAME);
    private final GateSubsystem nectarGate = new GateSubsystem(Constants.GATE_2_SERVO_NAME);
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    // the rpm tables from Constants
    private final LookupTable pollenTable = new LookupTable(Constants.POLLEN_TABLE_IN, Constants.POLLEN_TABLE_RPM);
    private final LookupTable nectarTable = new LookupTable(Constants.NECTAR_TABLE_IN, Constants.NECTAR_TABLE_RPM);

    // false = pollen, true = nectar
    private boolean nectar = false;
    // is the flywheel on
    private boolean on = false;
    // how far you put the robot, you type it in with the dpad
    private double distance = 50;
    // the speed we are testing
    private double rpm;
    // shots you counted
    private int made = 0, missed = 0;
    // the last line we saved
    private String saved = "nothing yet";

    // buttons from the last loop
    private boolean lastA, lastX, lastB, lastY, lastUp, lastDown, lastLeft, lastRight;
    private long lastLoopNs = 0;

    // runs once on INIT
    @Override
    public void init() {
        // faster sensor reading
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find all the hardware
        pollenWheel.init(hardwareMap);
        nectarWheel.init(hardwareMap);
        pollenTurret.init(hardwareMap);
        nectarTurret.init(hardwareMap);
        pollenGate.init(hardwareMap);
        nectarGate.init(hardwareMap);
        indexer.init(hardwareMap);

        // start at the rpm from the table
        useTable();
    }

    // runs over and over after START
    @Override
    public void loop() {
        // L1 = pollen, R1 = nectar
        if (gamepad1.left_bumper && nectar) pick(false);
        if (gamepad1.right_bumper && !nectar) pick(true);

        // right / left = distance, up / down = rpm
        // each press is 5 in. changing it goes back to the table rpm
        if (gamepad1.dpad_right && !lastRight) moveTo(distance + 5);
        if (gamepad1.dpad_left && !lastLeft) moveTo(distance - 5);
        // 25 rpm each press
        if (gamepad1.dpad_up && !lastUp) changeRpm(25);
        if (gamepad1.dpad_down && !lastDown) changeRpm(-25);

        // cross = flywheel, square = made it, circle = missed, triangle = save
        if (gamepad1.a && !lastA) on = !on;
        // ++ = add 1
        if (gamepad1.x && !lastX) made++;
        if (gamepad1.b && !lastB) missed++;
        if (gamepad1.y && !lastY) save();

        // remember the buttons
        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastB = gamepad1.b;
        lastY = gamepad1.y;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        // spin it, and point the turret straight
        if (on) {
            wheel().setRpm(rpm);
            // picks a turret, then points it at 0 (straight)
            (nectar ? nectarTurret : pollenTurret).aim(0);
        } else {
            wheel().stop();
        }

        // hold R2 to shoot. only opens the gate for the ball we picked
        boolean feed = on && gamepad1.right_trigger > 0.5;
        // open only if we are feeding and its the right ball. everything else = closed
        pollenGate.setPosition(feed && !nectar ? Constants.GATE_1_OPEN : Constants.GATE_1_CLOSED);
        nectarGate.setPosition(feed && nectar ? Constants.GATE_2_OPEN : Constants.GATE_2_CLOSED);
        indexer.setPower(feed ? Constants.INDEXER_FIRE_POWER : 0);

        showTelemetry();
    }

    // the flywheel we picked
    private FlywheelSubsystem wheel() {
        // true = nectar, false = pollen
        return nectar ? nectarWheel : pollenWheel;
    }

    // what the table says for this distance
    private double tableRpm() {
        return (nectar ? nectarTable : pollenTable).get(distance);
    }

    // go back to the table rpm and start counting over
    private void useTable() {
        // table rpm x the scale from Constants
        rpm = tableRpm() * (nectar ? Constants.NECTAR_RPM_SCALE : Constants.POLLEN_RPM_SCALE);
        made = 0;
        missed = 0;
    }

    // switch between pollen and nectar. stops the old one first
    private void pick(boolean nextIsNectar) {
        wheel().stop();
        on = false;
        nectar = nextIsNectar;
        useTable();
    }

    // change the distance, from 35 to 65 in
    private void moveTo(double inches) {
        distance = Math.max(35, Math.min(65, inches));
        useTable();
    }

    // new rpm, so start counting over
    private void changeRpm(double amount) {
        rpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, rpm + amount));
        made = 0;
        missed = 0;
    }

    // adds one line to shot_test.csv on the robot
    private void save() {
        // no shots, nothing to save
        if (made + missed == 0) {
            saved = "NO SHOTS COUNTED, press square or circle first";
            return;
        }

        // one line with commas, so it opens in excel
        String row = String.format("%s,%.0f,%.0f,%d,%d,%.3f,%.1f", nectar ? "nectar" : "pollen",
                distance, rpm, made, missed, rpm / tableRpm(), battery());
        File file = file();
        // a new file needs the names on top first
        boolean isNew = !file.exists();

        // true = add to the end, dont erase
        try (FileWriter out = new FileWriter(file, true)) {
            if (isNew) out.write("ball,distance_in,rpm,made,missed,scale,battery\n");
            out.write(row + "\n");
            saved = row;
            made = 0;
            missed = 0;
        } catch (IOException e) {
            // saving failed, show it so you can write it down
            saved = "COULDNT SAVE, write it down: " + row;
        }
    }

    // where the file goes
    protected File file() {
        return new File(AppUtil.FIRST_FOLDER, "shot_test.csv");
    }

    // battery volts. a low battery shoots shorter
    private double battery() {
        // checks every hub and keeps the highest number
        double volts = 0;
        for (VoltageSensor sensor : hardwareMap.getAll(VoltageSensor.class)) {
            volts = Math.max(volts, sensor.getVoltage());
        }
        return volts;
    }

    // words on the screen
    private void showTelemetry() {
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!wheel().isConnected()) telemetry.addLine("NO MOTOR " + wheel().getName());
        telemetry.addData("Ball (L1 pollen, R1 nectar)", nectar ? "NECTAR" : "POLLEN");
        telemetry.addData("Distance (dpad L/R)", "%.0f in", distance);
        // measure this on the floor with a tape and put the robot there
        telemetry.addData("Tape: turret middle to under the front edge", "%.1f in", distance - Constants.HIVE_EDGE_IN);
        telemetry.addData("Flywheel (cross)", on ? "ON, hold R2 to feed" : "off");
        telemetry.addData("Rpm (dpad U/D)", "%.0f, want %.0f", wheel().getRpm(), rpm);
        telemetry.addData("Made (square) / missed (circle)", "%d / %d", made, missed);
        // when shots go in, this is the number for Constants
        telemetry.addData("SCALE at this rpm", "%.3f", rpm / tableRpm());
        telemetry.addData("Saved (triangle)", saved);
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    // runs once on STOP, everything off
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
