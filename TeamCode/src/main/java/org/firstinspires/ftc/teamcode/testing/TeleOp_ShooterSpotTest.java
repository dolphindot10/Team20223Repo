package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.utils.Constants;

import java.io.File;

// park on a spot, find the rpm and hood that work, save it
// dpad up/down = rpm, dpad left/right = hood, right stick = wheel gap
// L1/R1 = spot A to H, square = pollen mode, triangle = nectar mode
// cross = save pollen, circle = save nectar
// hold R2 = feed, L2 = flywheel off/on
@TeleOp(name = "TeleOp_ShooterSpotTest", group = "Testing")
public class TeleOp_ShooterSpotTest extends OpMode {

    ShooterTestSubsystem shooter = new ShooterTestSubsystem();
    ShotLog log;
    ElapsedTime loopTimer = new ElapsedTime();

    int spot = 0;
    double rpm = 0;
    boolean wheelOn = false;
    // true while a ball is going up, so we dont switch balls. only the feed test uses it
    boolean feeding = false;
    // TeleOp_ShooterPollenTest turns this on
    boolean pollenOnly = false;
    String message = "nothing saved yet";

    // last loop's buttons so one press = one step
    boolean lastUp, lastDown, lastLeft, lastRight, lastL1, lastR1, lastL2;
    boolean lastCross, lastCircle, lastSquare, lastTriangle;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter.init(hardwareMap);
        log = new ShotLog(logFile());
    }

    // where the saved shots live on the hub
    protected File logFile() {
        return new File(AppUtil.FIRST_FOLDER, "shooter_spots.csv");
    }

    @Override
    public void init_loop() {
        telemetry.addData("Battery", "%.1f V", volts());
        if (!shooter.hasTransfer()) telemetry.addLine(Constants.TRANSFER_MOTOR_NAME + " NOT IN CONFIG, R2 wont feed");
        // both tables so you can read them without starting
        showTable(false);
        if (!pollenOnly) showTable(true);
        telemetry.update();
    }

    @Override
    public void loop() {
        // flywheel
        if (gamepad1.dpad_up && !lastUp) changeRpm(TestConstants.RPM_STEP);
        if (gamepad1.dpad_down && !lastDown) changeRpm(-TestConstants.RPM_STEP);
        boolean l2 = gamepad1.left_trigger > 0.5;
        if (l2 && !lastL2) wheelOn = !wheelOn;
        shooter.setRpm(wheelOn ? rpm : 0);

        // hood and wheel gap
        if (gamepad1.dpad_right && !lastRight) shooter.nudgeHood(TestConstants.HOOD_STEP);
        if (gamepad1.dpad_left && !lastLeft) shooter.nudgeHood(-TestConstants.HOOD_STEP);
        double stick = -gamepad1.right_stick_y;
        if (Math.abs(stick) > 0.2) shooter.nudgeMover(stick * TestConstants.MOVER_STEP);

        // which ball and which spot
        if (gamepad1.square && !lastSquare && !feeding) shooter.setNectar(false);
        if (gamepad1.triangle && !lastTriangle && !feeding && !pollenOnly) shooter.setNectar(true);
        int spots = TestConstants.SPOT_NAMES.length;
        if (gamepad1.right_bumper && !lastR1) spot = (spot + 1) % spots;
        if (gamepad1.left_bumper && !lastL1) spot = (spot + spots - 1) % spots;

        if (gamepad1.cross && !lastCross) save(false);
        if (gamepad1.circle && !lastCircle && !pollenOnly) save(true);

        feedControls();

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastL1 = gamepad1.left_bumper;
        lastR1 = gamepad1.right_bumper;
        lastL2 = l2;
        lastCross = gamepad1.cross;
        lastCircle = gamepad1.circle;
        lastSquare = gamepad1.square;
        lastTriangle = gamepad1.triangle;

        telemetry.addData("MODE", shooter.isNectar() ? "NECTAR" : "POLLEN");
        telemetry.addData("SPOT", "%s  %s", ShotLog.letter(spot), TestConstants.SPOT_NAMES[spot]);
        telemetry.addData("RPM", "%.0f %s", rpm, wheelOn ? "" : "(OFF, press L2)");
        telemetry.addData("Left / right rpm", "%.0f / %.0f", shooter.getLeftRpm(), shooter.getRightRpm());
        telemetry.addData("Battery", "%.1f V", volts());
        telemetry.addData("Hood", servoText(shooter.hasHood(), shooter.getHood()));
        telemetry.addData("Wheel gap", servoText(shooter.hasMover(), shooter.getMover()));
        showExtra();
        telemetry.addData("SAVE", message);
        showTable(shooter.isNectar());
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    // both hubs read the same battery, use the lowest. NaN = no reading
    protected double volts() {
        double lowest = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.getAll(VoltageSensor.class)) {
            double v = sensor.getVoltage();
            if (v > 0 && !(v >= lowest)) lowest = v;
        }
        return lowest;
    }

    // the feed test swaps these two out for its own
    protected void feedControls() {
        shooter.feed(gamepad1.right_trigger > 0.5);
    }

    protected void showExtra() {
    }

    private void changeRpm(double step) {
        // only starts the wheel from 0. if L2 turned it off, only L2 turns it back on
        if (rpm == 0 && step > 0) wheelOn = true;
        rpm = Math.max(0, Math.min(TestConstants.MAX_RPM, rpm + step));
    }

    protected void save(boolean nectar) {
        String ball = nectar ? "NECTAR" : "POLLEN";
        if (shooter.isNectar() != nectar) {
            message = "NOT saved, switch to " + ball + " mode first";
        } else if (!wheelOn || rpm == 0) {
            message = "NOT saved, flywheel is off";
        } else {
            write(nectar, spot, rpm, shooter.getHood(), shooter.getMover(), volts());
        }
    }

    protected void write(boolean nectar, int spot, double rpm, double hood, double mover, double volts) {
        if (shooter.hasHood() && Double.isNaN(hood)) {
            message = "NOT saved, move the hood first";
        } else if (shooter.hasMover() && Double.isNaN(mover)) {
            message = "NOT saved, move the wheel gap first";
        } else if (log.save(nectar, spot, TestConstants.SPOT_DISTANCES[spot], rpm, hood, mover, volts)) {
            message = "saved " + (nectar ? "NECTAR" : "POLLEN") + " at " + ShotLog.letter(spot);
        } else {
            message = "SAVE FAILED, write it down";
        }
    }

    // one line per spot, > is the one we're on
    private void showTable(boolean nectar) {
        telemetry.addLine(nectar ? "--- NECTAR TABLE ---" : "--- POLLEN TABLE ---");
        for (int i = 0; i < TestConstants.SPOT_NAMES.length; i++) {
            String row = log.get(nectar, i);
            String shot = "---";
            if (row != null) {
                String[] p = row.split(",");
                shot = p[3] + " rpm   hood " + p[4] + "   gap " + p[5] + "   " + p[6] + " V";
            }
            telemetry.addLine((i == spot ? "> " : "  ") + ShotLog.letter(i) + "  "
                    + TestConstants.SPOT_DISTANCES[i] + " in   " + shot);
        }
    }

    protected String servoText(boolean found, double position) {
        if (!found) return "NOT IN CONFIG";
        if (Double.isNaN(position)) {
            return String.format("first press JUMPS to %.3f, hands clear", TestConstants.SERVO_START_POS);
        }
        return String.format("%.3f", position);
    }

    @Override
    public void stop() {
        shooter.stop();
        shooter.feed(false);
    }
}
