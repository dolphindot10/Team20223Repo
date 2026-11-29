package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

import java.util.ArrayList;
import java.util.List;

/**
 * Finds servo positions for the subsystems. NOT for matches. Uses gamepad 1.
 *
 * No servo moves until you press A for it. Missing devices are skipped instead of crashing.
 * Saved values are only shown on screen: copy them into the subsystem files before you stop.
 */
@TeleOp(name = "TeleOp_Calibration", group = "Test")
public class TeleOp_Calibration extends OpMode {

    private static final double SMALL_STEP = 0.005;
    private static final double BIG_STEP = 0.02;

    /** One servo, or a pair that always gets the same position. */
    private static class Item {
        final String name;
        final Servo[] servos;      // an entry is null if it is missing from the robot config
        final String[] labels;
        final Double[] saved;      // null = not saved yet
        double pos;
        boolean enabled = false;
        int label = 0;

        Item(String name, double startPos, String[] labels, Servo... servos) {
            this.name = name;
            this.pos = startPos;
            this.labels = labels;
            this.saved = new Double[labels.length];
            this.servos = servos;
        }

        boolean missing() {
            for (Servo s : servos) if (s == null) return true;
            return false;
        }

        void moveTo(double target) {
            if (!enabled) return;
            pos = Math.max(0.0, Math.min(1.0, target));
            for (Servo s : servos) s.setPosition(pos);
        }
    }

    private final List<Item> items = new ArrayList<>();
    private int selected = 0;

    private DcMotorEx transferMotor;
    private boolean motorRunning = false;
    private double lastRunSec = 0.0;
    private final ElapsedTime motorTimer = new ElapsedTime();

    private boolean lastUp, lastDown, lastLeft, lastRight, lastLB, lastRB, lastA, lastB, lastX, lastY;

    @Override
    public void init() {
        Servo grip1 = hardwareMap.tryGet(Servo.class, "transferServo1");
        Servo grip2 = hardwareMap.tryGet(Servo.class, "transferServo2");
        // Must match TransferSubsystem.
        if (grip1 != null) grip1.setDirection(Servo.Direction.FORWARD);
        if (grip2 != null) grip2.setDirection(Servo.Direction.REVERSE);

        items.add(new Item("GRIP (transferServo1+2)", TransferSubsystem.RELEASE_POS,
                new String[]{"RELEASE_POS", "GRIP_POS"}, grip1, grip2));

        items.add(new Item("SPINDEXER (spindexerServo1+2)", SpindexerSubsystem.INTAKE_POS[0],
                new String[]{"INTAKE_POS slot 1", "INTAKE_POS slot 2", "INTAKE_POS slot 3", "INTAKE_POS slot 4",
                        "TRANSFER_POS slot 1", "TRANSFER_POS slot 2", "TRANSFER_POS slot 3", "TRANSFER_POS slot 4"},
                hardwareMap.tryGet(Servo.class, "spindexerServo1"),
                hardwareMap.tryGet(Servo.class, "spindexerServo2")));

        items.add(new Item("TURRET (turretServo)", ShooterSubsystem.Config.TURRET_CENTER,
                new String[]{"TURRET_CENTER", "90 deg left", "90 deg right"},
                hardwareMap.tryGet(Servo.class, "turretServo")));

        items.add(new Item("HOOD (hoodServo)", 0.25,
                new String[]{"hood down", "hood up"},
                hardwareMap.tryGet(Servo.class, "hoodServo")));

        items.add(new Item("FLYWHEEL GAP (flywheelShiftServo)", 0.1,
                new String[]{"Y button position", "X button position"},
                hardwareMap.tryGet(Servo.class, "flywheelShiftServo")));

        transferMotor = hardwareMap.tryGet(DcMotorEx.class, "transferMotor");
        if (transferMotor != null) {
            transferMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("Calibration ready. Nothing moves until you press A after start.");
        for (Item item : items) {
            if (item.missing()) telemetry.addData("MISSING FROM CONFIG", item.name);
        }
        if (transferMotor == null) telemetry.addData("MISSING FROM CONFIG", "transferMotor");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Pick a device
        if (gamepad1.dpad_right && !lastRight) selected = (selected + 1) % items.size();
        if (gamepad1.dpad_left && !lastLeft) selected = (selected + items.size() - 1) % items.size();
        Item item = items.get(selected);

        // A: turn this device on. It jumps to the position shown on screen.
        if (gamepad1.a && !lastA && !item.missing()) {
            item.enabled = true;
            item.moveTo(item.pos);
        }

        // Nudge, one step per press
        if (gamepad1.dpad_up && !lastUp) item.moveTo(item.pos + SMALL_STEP);
        if (gamepad1.dpad_down && !lastDown) item.moveTo(item.pos - SMALL_STEP);
        if (gamepad1.right_bumper && !lastRB) item.moveTo(item.pos + BIG_STEP);
        if (gamepad1.left_bumper && !lastLB) item.moveTo(item.pos - BIG_STEP);

        // X: next label   Y: save into the label   B: go to the saved value
        if (gamepad1.x && !lastX) item.label = (item.label + 1) % item.labels.length;
        if (gamepad1.y && !lastY && item.enabled) item.saved[item.label] = item.pos;
        if (gamepad1.b && !lastB && item.saved[item.label] != null) item.moveTo(item.saved[item.label]);

        // Hold RIGHT TRIGGER: run the transfer motor and time it, for FEED_SEC
        if (transferMotor != null) {
            boolean run = gamepad1.right_trigger > 0.5;
            if (run && !motorRunning) motorTimer.reset();
            if (run) lastRunSec = motorTimer.seconds();
            motorRunning = run;
            transferMotor.setPower(run ? TransferSubsystem.FEED_POWER : 0.0);
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        telemetry.addData("DEVICE (d-pad L/R)", item.name);
        if (item.missing()) {
            telemetry.addLine("MISSING FROM CONFIG - check the names");
        } else if (!item.enabled) {
            telemetry.addData("OFF", "press A, it will jump to %.3f. Hands clear!", item.pos);
        } else {
            telemetry.addData("POSITION", "%.3f", item.pos);
        }
        telemetry.addLine("d-pad U/D: 0.005   bumpers: 0.02");
        telemetry.addLine("X: next label   Y: save   B: go to saved   RT: transfer motor");
        if (item.name.startsWith("SPINDEXER")) {
            telemetry.addLine("Open the grip before turning the spindexer!");
        }
        for (int i = 0; i < item.labels.length; i++) {
            telemetry.addData((i == item.label ? "> " : "  ") + item.labels[i],
                    item.saved[i] == null ? "---" : String.format("%.3f", item.saved[i]));
        }
        telemetry.addData("Transfer motor last run", "%.2f sec", lastRunSec);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (transferMotor != null) transferMotor.setPower(0.0);
    }
}
