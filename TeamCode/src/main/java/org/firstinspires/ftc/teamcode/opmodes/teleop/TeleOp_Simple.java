package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.auto.Auto_TC3;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.Constants;

// everything by hand, plus L1 turns to our hive and shoots. one ps5 controller (gamepad1)
// INIT: cross = blue, circle = red
// L1 turn to the closest cell of our hive and shoot. L1 again or any drive stick stops it
// options = robot is on the start spot (fixes where it thinks it is)
// left stick drive/strafe, right stick turn, R1 slow
// R2 intake in, L2 intake out
// square transfer up, cross transfer back
// dpad left/right spin the spindexer. L1 moves it to each ball by itself
// triangle flywheel on/off, dpad up/down rpm +/-100, circle stops everything
@TeleOp(name = "TeleOp_Simple", group = "Competition")
public class TeleOp_Simple extends OpMode {

    private final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final TransferSubsystem transfer = new TransferSubsystem();
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final TurretSubsystem turret = new TurretSubsystem();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final AimingHelper aiming = new AimingHelper(true);

    // L1 turn and shoot
    private boolean autoShoot = false;
    private boolean feeding = false;
    private String shootMessage = "L1 to shoot";
    private final ElapsedTime turnTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();

    private boolean flywheelOn = false;
    private double flywheelRpm = Constants.BASE_SHOOTER_RPM;

    // last loop's buttons so one press = one step
    private boolean lastTriangle = false;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastL1 = false;
    private boolean handSpinning = false;

    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drivetrain.init(hardwareMap);
        intake.init(hardwareMap);
        transfer.init(hardwareMap);
        spindexer.init(hardwareMap);
        shooter.init(hardwareMap);
        turret.init(hardwareMap);
        localization.init(hardwareMap);
        turret.center();

        showMissing();
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.cross) aiming.setAlliance(false);
        if (gamepad1.circle) aiming.setAlliance(true);
        telemetry.addData("Alliance", aiming.isRed() ? "RED (cross = blue)" : "BLUE (circle = red)");
        telemetry.addLine("keep the robot still until start");
        telemetry.addLine("put spindexer slot 1 at the intake BEFORE init");
        spindexer.update();
        showMissing();
        telemetry.update();
    }

    @Override
    public void start() {
        // start where auto left us, or the default spot if no auto ran
        localization.setPose(Auto_TC3.lastPose != null ? Auto_TC3.lastPose : startSpot());
    }

    @Override
    public void loop() {
        localization.update();
        if (gamepad1.options) localization.setPose(startSpot());
        Pose pose = localization.pose();
        aiming.pickNearestCell(pose);

        // DRIVE
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double turn = deadband(gamepad1.right_stick_x);
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;

        // L1 starts and stops it, so do the sticks and circle
        if (gamepad1.left_bumper && !lastL1) {
            if (autoShoot) stopAutoShoot("stopped");
            else startAutoShoot();
        }
        lastL1 = gamepad1.left_bumper;
        if (autoShoot && (forward != 0 || strafe != 0 || turn != 0 || gamepad1.circle)) stopAutoShoot("stopped");
        if (autoShoot) turnAndShoot(pose);

        if (!autoShoot) drivetrain.driveRobotCentric(forward, strafe, turn, speed);

        // INTAKE
        if (gamepad1.right_trigger > 0.1) {
            intake.runActive(getRuntime());
        } else if (gamepad1.left_trigger > 0.1) {
            intake.runReverse();
        } else {
            intake.stop();
        }

        // TRANSFER
        if (feeding || gamepad1.square) {
            transfer.runManual(TransferSubsystem.FEED_POWER);
        } else if (gamepad1.cross) {
            transfer.runManual(-TransferSubsystem.FEED_POWER);
        } else {
            transfer.runManual(0);
        }

        // SPINDEXER (only spins while held)
        if (gamepad1.dpad_right) {
            spindexer.spin(Constants.SPINDEXER_POWER);
        } else if (gamepad1.dpad_left) {
            spindexer.spin(-Constants.SPINDEXER_POWER);
        } else if (handSpinning) {
            spindexer.spin(0); // only on release, so it doesnt cancel a slot move
        }
        handSpinning = gamepad1.dpad_right || gamepad1.dpad_left;
        spindexer.update();

        // FLYWHEEL
        if (gamepad1.triangle && !lastTriangle) flywheelOn = !flywheelOn;
        if (gamepad1.dpad_up && !lastUp) flywheelRpm = Math.min(5500, flywheelRpm + 100);
        if (gamepad1.dpad_down && !lastDown) flywheelRpm = Math.max(0, flywheelRpm - 100);
        if (gamepad1.circle) flywheelOn = false;
        lastTriangle = gamepad1.triangle;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // L1 picks its own speed in turnAndShoot
        if (!autoShoot) shooter.setRpm(flywheelOn ? flywheelRpm : 0);

        showMissing();
        telemetry.addData("Shoot", shootMessage);
        telemetry.addData("Spindexer", spindexer.hasPosition() ? "slot " + (spindexer.getSlot() + 1)
                : "NO AXON WIRE, aim slots by hand. " + (spindexer.getProblem() == null ? "" : spindexer.getProblem()));
        telemetry.addData("Hive", "%s %s cell, %.0f in away, %.0f deg off", aiming.isRed() ? "red" : "blue",
                aiming.isFarCellUp() ? "far" : "audience", aiming.getDistance(pose), aiming.getRobotTurn(pose));
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Flywheel", "%s, target %.0f", autoShoot || flywheelOn ? "ON" : "off", shooter.getTargetRpm());
        // one of these stuck at 0 while on = check that encoder cable, turn it off
        telemetry.addData("Left / right rpm", "%.0f / %.0f", shooter.getMotor1Rpm(), shooter.getMotor2Rpm());
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        intake.stop();
        transfer.stop();
        spindexer.stop();
        shooter.stop();
    }

    private void startAutoShoot() {
        if (!localization.isConnected()) {
            shootMessage = "NO PINPOINT, aim by hand";
            return;
        }
        autoShoot = true;
        turnTimer.reset();
        if (spindexer.hasPosition()) spindexer.goToTransfer();
    }

    private void stopAutoShoot(String why) {
        autoShoot = false;
        feeding = false;
        drivetrain.stop();
        if (spindexer.hasPosition()) spindexer.stop();
        shootMessage = why + ", L1 to shoot";
    }

    // turn the whole robot at the hive, then feed when the flywheel is ready
    private void turnAndShoot(Pose pose) {
        double distance = aiming.getDistance(pose);
        shooter.aimAt(distance);
        shooter.update();

        double off = aiming.getRobotTurn(pose); // + = hive is to the left
        boolean linedUp = Math.abs(off) <= Constants.HIVE_AIM_DEG;

        double power = 0;
        if (linedUp) {
            turnTimer.reset();
        } else {
            power = Math.max(Constants.HIVE_TURN_MIN_POWER, Math.min(Constants.AIM_MAX_POWER, Math.abs(off) * Constants.AIM_KP));
        }
        // turning right is + on the drivetrain
        drivetrain.driveRobotCentric(0, 0, -Math.signum(off) * power, 1.0);

        // wheels are probably backwards if it cant line up
        if (turnTimer.seconds() > Constants.AIM_TIMEOUT_SEC) {
            stopAutoShoot("COULDNT LINE UP");
            return;
        }

        // finish a ball once it starts, the rpm dips when it goes through
        if (feeding && feedTimer.seconds() >= TransferSubsystem.FEED_SEC) {
            feeding = false;
            // bring the next ball over
            if (spindexer.hasPosition()) {
                spindexer.next();
                spindexer.goToTransfer();
            }
        }

        boolean inRange = shooter.inRange(distance);
        boolean ballThere = !spindexer.hasPosition() || spindexer.isSettled();
        if (!feeding && linedUp && inRange && ballThere && shooter.isReady()) {
            feeding = true;
            feedTimer.reset();
        }

        if (!inRange) shootMessage = "OUT OF RANGE, move";
        else if (!linedUp) shootMessage = "turning";
        else shootMessage = feeding ? "SHOOTING" : "spinning up";
    }

    private Pose startSpot() {
        double[] s = Constants.TELEOP_START;
        return new Pose(s[0], s[1], Math.toRadians(s[2]));
    }

    // small stick drift counts as 0
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // warn about anything not in the config
    private void showMissing() {
        if (!drivetrain.isConnected()) telemetry.addLine("MISSING: " + drivetrain.missingMotors());
        if (!localization.isConnected()) telemetry.addLine("MISSING: pinpoint (L1 wont work)");
        if (!intake.isConnected()) telemetry.addLine("MISSING: intake motor");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: transfer motor");
        if (!spindexer.isConnected()) telemetry.addLine("MISSING: a spindexer servo");
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
    }
}
