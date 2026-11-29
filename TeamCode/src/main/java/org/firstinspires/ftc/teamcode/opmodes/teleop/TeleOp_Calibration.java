package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

import java.util.ArrayList;
import java.util.List;

/**
 * Finds servo positions for the subsystems. NOT for matches. Uses gamepad 1.
 *
 * No servo moves until you press A for it. Missing devices are skipped instead of crashing.
 * Saved values are only shown on screen: copy them into utils/Constants (grip spots go in
 * TransferSubsystem) before you stop.
 *
 * Spindexer (continuous rotation): hold LEFT TRIGGER, time how long one slot takes.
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

    private double lastSpinSec = 0.0;
    private boolean spinning = false;
    private final ElapsedTime spinTimer = new ElapsedTime();
    private com.qualcomm.robotcore.hardware.CRServo spin1, spin2;

    private DcMotorEx transferMotor;
    private boolean motorRunning = false;
    private double lastRunSec = 0.0;
    private final ElapsedTime motorTimer = new ElapsedTime();

    private boolean lastUp, lastDown, lastLeft, lastRight, lastLB, lastRB, lastA, lastB, lastX, lastY;

    @Override
    public void init() {
        Servo grip1 = hardwareMap.tryGet(Servo.class, Constants.TRANSFER_SERVO_1_NAME);
        Servo grip2 = hardwareMap.tryGet(Servo.class, Constants.TRANSFER_SERVO_2_NAME);
        // Must match TransferSubsystem.
        if (grip1 != null) grip1.setDirection(Servo.Direction.FORWARD);
        if (grip2 != null) grip2.setDirection(Servo.Direction.REVERSE);

        items.add(new Item("GRIP (both transfer servos)", TransferSubsystem.RELEASE_POS,
                new String[]{"RELEASE_POS", "GRIP_POS"}, grip1, grip2));

        // same pulse range as the turret subsystem or the numbers wont match
        ServoImplEx turretServo = hardwareMap.tryGet(ServoImplEx.class, Constants.TURRET_SERVO_NAME);
        if (turretServo != null) {
            turretServo.setPwmRange(new PwmControl.PwmRange(Constants.TURRET_PWM_MIN_US, Constants.TURRET_PWM_MAX_US));
        }
        items.add(new Item("TURRET (turretServo)", Constants.TURRET_CENTER_POS,
                new String[]{"TURRET_CENTER_POS", "90 deg left", "90 deg right"},
                turretServo));

        items.add(new Item("HOOD (hoodServo)", 0.25,
                new String[]{"HOOD_DOWN_POS", "HOOD_UP_POS"},
                hardwareMap.tryGet(Servo.class, Constants.HOOD_SERVO_NAME)));

        items.add(new Item("FLYWHEEL GAP (flywheelShiftServo)", 0.1,
                new String[]{"MOVER_POLLEN_POS", "MOVER_NECTAR_POS"},
                hardwareMap.tryGet(Servo.class, Constants.MOVER_SERVO_NAME)));

        spin1 = hardwareMap.tryGet(com.qualcomm.robotcore.hardware.CRServo.class, Constants.SPINDEXER_SERVO_1_NAME);
        spin2 = hardwareMap.tryGet(com.qualcomm.robotcore.hardware.CRServo.class, Constants.SPINDEXER_SERVO_2_NAME);
        if (Constants.SPINDEXER_SERVO_1_REVERSED && spin1 != null) {
            spin1.setDirection(com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE);
        }
        if (Constants.SPINDEXER_SERVO_2_REVERSED && spin2 != null) {
            spin2.setDirection(com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE);
        }

        transferMotor = hardwareMap.tryGet(DcMotorEx.class, Constants.TRANSFER_MOTOR_NAME);
        if (transferMotor != null) {
            transferMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("Calibration ready. Nothing moves until you press A after start.");
        for (Item item : items) {
            if (item.missing()) telemetry.addData("MISSING FROM CONFIG", item.name);
        }
        if (transferMotor == null) telemetry.addData("MISSING FROM CONFIG", Constants.TRANSFER_MOTOR_NAME);
        if (spin1 == null || spin2 == null) telemetry.addData("MISSING FROM CONFIG", "a spindexer servo");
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

        // Hold LEFT TRIGGER: spin the spindexer and time it. open the grip first!
        if (spin1 != null && spin2 != null) {
            boolean spin = gamepad1.left_trigger > 0.5;
            if (spin && !spinning) spinTimer.reset();
            if (spin) lastSpinSec = spinTimer.seconds();
            spinning = spin;
            // both always the same, theyre on one gear
            spin1.setPower(spin ? Constants.SPINDEXER_POWER : 0.0);
            spin2.setPower(spin ? Constants.SPINDEXER_POWER : 0.0);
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
        telemetry.addLine("LT: spin spindexer (open the grip first!)");
        telemetry.addData("Spindexer last spin", "%.2f sec", lastSpinSec);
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
        if (spin1 != null) spin1.setPower(0.0);
        if (spin2 != null) spin2.setPower(0.0);
    }
}
