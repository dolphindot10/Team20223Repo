package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.ShooterConfig;
import org.firstinspires.ftc.teamcode.utils.ShotCsvLog;

import java.io.File;
import java.util.ArrayDeque;

// field test for the fixed 70 deg hood (tools/ftc_shooter_sim README 7b). robot doesnt drive, push it or park it
// every ball shot goes in /sdcard/FIRST/shooter_shots.csv once you say if it went in
// INIT: X = blue, B = red
// gamepad1: dpad up/down = rpm +-25, back = rpm from the table for this distance, B = stop wheel
//           dpad right/left = hood +-0.005 (only moves if USE_HOOD is on)
//           hold RT = shoot when ready, hold left stick click = shoot anyway
//           A = that ball SCORED, X = MISSED (oldest ball not marked yet)
//           bumpers = manual distance +-6in (only if pedro isnt working), Y = hive tipped
// gamepad2: A = pollen/nectar, dpad right/left = nudge mover (to find MOVER_POLLEN_POS)
@TeleOp(name = "TeleOp_ShooterTuning", group = "Test")
public class TeleOp_ShooterTuning extends OpMode {

    ShooterSubsystem shooter = new ShooterSubsystem();
    TransferSubsystem transfer = new TransferSubsystem();
    SpindexerSubsystem spindexer = new SpindexerSubsystem();
    AimingHelper aiming = new AimingHelper(false);
    ShotCsvLog log;
    VoltageSensor battery;

    // null if pedro isnt set up
    Follower follower;

    double rpm = 0;
    double hoodPos = ShooterConfig.HOOD_70_DEG_POS;
    double manualDistance = 48; // shooter exit to the NEAR EDGE of the cell, tape measure
    double moverPos = Constants.MOVER_POLLEN_POS;

    // shots waiting for A / X. the newest one is still watching its rpm dip
    ArrayDeque<ShotCsvLog.Shot> unmarked = new ArrayDeque<>();
    ShotCsvLog.Shot watching = null;
    TransferSubsystem.State lastState = TransferSubsystem.State.IDLE;

    // lowest rpm since the first ball of this burst. NaN = no burst yet
    double burstMin = Double.NaN;
    boolean inBurst = false;

    String message = "";
    int scored = 0, missed = 0;

    ElapsedTime loopTimer = new ElapsedTime();

    // last loop's buttons so one press = one step
    boolean lastUp, lastDown, lastLeft, lastRight, lastA, lastB, lastX, lastY, lastLB, lastRB, lastBack;
    boolean last2A, last2Left, last2Right;

    @Override
    public void init() {
        // read all sensors in one go each loop, way faster
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        shooter.init(hardwareMap);
        transfer.init(hardwareMap); // before the spindexer, so the grip is open before it turns
        spindexer.init(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        log = new ShotCsvLog(new File(AppUtil.FIRST_FOLDER, "shooter_shots.csv"));

        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        if (follower != null) {
            follower.setPose(new Pose(Constants.TEST_START_X, Constants.TEST_START_Y,
                    Math.toRadians(Constants.TEST_START_HEADING_DEG)));
        }
    }

    @Override
    public void init_loop() {
        // pick alliance
        if (gamepad1.x) aiming.setAlliance(false);
        if (gamepad1.b) aiming.setAlliance(true);
        telemetry.addData("Alliance", aiming.isRed() ? "RED" : "BLUE");
        telemetry.addData("Pedro", follower == null ? "not set up, using manual distance" : "ok");
        telemetry.addData("RPM table", ShooterConfig.LUT_MODE);
        telemetry.addData("Log", log.getFile().getPath());
        telemetry.update();
    }

    @Override
    public void loop() {
        double now = getRuntime();

        // distance from pedro if it works, otherwise the manual one
        double distance = manualDistance;
        if (follower != null) {
            follower.update();
            distance = aiming.getShotDistance(follower.pose());
        }

        // speed
        if (gamepad1.dpad_up && !lastUp) rpm += ShooterConfig.TUNING_RPM_STEP;
        if (gamepad1.dpad_down && !lastDown) rpm = Math.max(0, rpm - ShooterConfig.TUNING_RPM_STEP);
        if (gamepad1.back && !lastBack) rpm = Math.round(shooter.getTableRpm(distance) / 5.0) * 5.0;
        if (gamepad1.b && !lastB) rpm = 0;

        // hood
        if (gamepad1.dpad_right && !lastRight) hoodPos = Math.min(1, hoodPos + ShooterConfig.TUNING_HOOD_STEP);
        if (gamepad1.dpad_left && !lastLeft) hoodPos = Math.max(0, hoodPos - ShooterConfig.TUNING_HOOD_STEP);

        // manual distance for when pedro isnt working
        if (gamepad1.right_bumper && !lastRB) manualDistance += 6;
        if (gamepad1.left_bumper && !lastLB) manualDistance = Math.max(0, manualDistance - 6);

        if (gamepad1.y && !lastY) aiming.hiveTipped();

        // did the oldest unmarked ball go in?
        if (gamepad1.a && !lastA) mark(true);
        if (gamepad1.x && !lastX) mark(false);

        // ball type and mover (gamepad2)
        if (gamepad2.a && !last2A) {
            shooter.setNectar(!shooter.isNectar());
            moverPos = shooter.isNectar() ? Constants.MOVER_NECTAR_POS : Constants.MOVER_POLLEN_POS;
        }
        if (gamepad2.dpad_right && !last2Right) moverPos = Math.min(1, moverPos + 0.01);
        if (gamepad2.dpad_left && !last2Left) moverPos = Math.max(0, moverPos - 0.01);
        shooter.setMoverPosition(moverPos);

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;
        lastBack = gamepad1.back;
        last2A = gamepad2.a;
        last2Left = gamepad2.dpad_left;
        last2Right = gamepad2.dpad_right;

        shooter.setRpm(rpm);
        shooter.setHoodPosition(hoodPos);
        shooter.update();
        double actual = shooter.getActualRpm();

        // shoot. same rules as the match: only push a ball in once the wheel is ready
        boolean force = gamepad1.left_stick_button && rpm > 0;
        boolean wantFeed = force || (gamepad1.right_trigger > 0.5 && rpm > 0);
        transfer.update(spindexer, wantFeed, force || shooter.isReadyToFire());
        if (!transfer.isBusy() && !wantFeed) spindexer.goToIntake();
        spindexer.update();

        // the moment the transfer starts pushing = the ball is released
        TransferSubsystem.State state = transfer.getState();
        if (state == TransferSubsystem.State.FEEDING && lastState != TransferSubsystem.State.FEEDING) {
            if (!inBurst) burstMin = actual;
            inBurst = true;
            watching = release(now, distance, actual, force);
            unmarked.addLast(watching);
        }
        lastState = state;

        // track the dip until that ball is done going through
        if (watching != null) {
            watching.minRpm = Math.min(watching.minRpm, actual);
            if (state == TransferSubsystem.State.IDLE) watching = null;
        }
        if (inBurst) {
            burstMin = Math.min(burstMin, actual);
            if (!wantFeed && !transfer.isBusy()) inBurst = false;
        }

        // TELEMETRY
        telemetry.addData("Distance (in)", "%.1f to near edge %s", distance, follower == null ? "(manual)" : "(pedro)");
        telemetry.addData("RPM table", "%s says %.0f%s", ShooterConfig.LUT_MODE, shooter.getTableRpm(distance),
                shooter.inRange(distance) ? "" : " (OUT OF RANGE)");
        telemetry.addData("Target RPM", "%.0f", rpm);
        telemetry.addData("Measured RPM", "%.0f  (left %.0f, right %.0f)", actual,
                shooter.getMotor1Rpm(), shooter.getMotor2Rpm());
        telemetry.addData("Ready", "%s (within %.1f%%)", shooter.isReadyToFire(), ShooterConfig.READY_TOLERANCE_PCT);
        telemetry.addData("Burst dip", Double.isNaN(burstMin) ? "no shots yet"
                : String.format("min %.0f rpm (%.1f%% under target)%s", burstMin,
                        rpm > 0 ? (rpm - burstMin) / rpm * 100 : 0, inBurst ? " SHOOTING" : ""));
        telemetry.addData("Hood servo", "%.3f %s", hoodPos, Constants.USE_HOOD ? "" : "(USE_HOOD off, not moving)");
        telemetry.addData("Transfer", "%s%s", transfer.getState(), force ? " (FORCED)" : "");
        telemetry.addData("Ball", shooter.isNectar() ? "NECTAR" : "POLLEN");
        telemetry.addData("Mover pos", "%.2f", moverPos);
        telemetry.addData("Shots", "%d in, %d out, %d waiting for A/X, %d saved",
                scored, missed, unmarked.size(), log.getSavedCount());
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addData("Battery (V)", "%.2f", volts());
        telemetry.addData("Cell up", aiming.isFarCellUp() ? "far" : "audience");
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: transfer motor");
        telemetry.addData("Loop (ms)", "%.1f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    // everything we know about a ball the moment it leaves
    private ShotCsvLog.Shot release(double now, double distance, double actual, boolean forced) {
        ShotCsvLog.Shot s = new ShotCsvLog.Shot();
        s.timeSec = now;
        s.lutMode = ShooterConfig.LUT_MODE.name();
        s.distanceIn = distance;
        s.pedroDistance = follower != null;
        s.targetRpm = rpm;
        s.rpmAtRelease = actual;
        s.motor1Rpm = shooter.getMotor1Rpm();
        s.motor2Rpm = shooter.getMotor2Rpm();
        s.minRpm = actual;
        s.hoodPos = hoodPos;
        s.batteryV = volts();
        s.forced = forced;
        return s;
    }

    // save the oldest ball that hasnt been marked yet
    private void mark(boolean wentIn) {
        ShotCsvLog.Shot s = unmarked.pollFirst();
        if (s == null) {
            message = "no ball to mark, shoot first";
            return;
        }
        if (s == watching) watching = null; // stop its dip here
        s.scored = wentIn;
        if (wentIn) scored++;
        else missed++;
        message = log.append(s)
                ? String.format("saved: %.0f in, %.0f rpm, %s", s.distanceIn, s.rpmAtRelease, wentIn ? "IN" : "MISS")
                : "DIDNT SAVE, check the hub storage";
    }

    private double volts() {
        return battery == null ? Double.NaN : battery.getVoltage();
    }

    @Override
    public void stop() {
        shooter.stop();
        transfer.stop();
        spindexer.stop();
    }
}
