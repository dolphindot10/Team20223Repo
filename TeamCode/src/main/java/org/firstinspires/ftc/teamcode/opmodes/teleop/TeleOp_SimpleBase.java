package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.auto.Auto_TC3;
import org.firstinspires.ftc.teamcode.subsystems.BallColorSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.AutoFireGate;
import org.firstinspires.ftc.teamcode.utils.Constants;

// shared by TeleOp_SimpleRed and TeleOp_SimpleBlue
//
// pollen only
// CONTROLLER 1 (driver, logitech, switch on the back on X)
// left stick drive/strafe, right stick turn, RB slow, RT intake in, LT intake out
// back = robot is on the start spot
//
// CONTROLLER 2 (shooter, ps5)
// L1 face our closest hive cell and spin up. L1 again or the driver's sticks let go
// hold R2 = AUTO FIRE: spins the flywheel to the lookup table rpm for where we are right now
//           (keeps changing as the robot moves) and only feeds a ball once its READY
// hold L2 = feed now, no checks (if the ready check is stuck)
// controller vibrates when its READY until you press R2
// triangle flywheel on/off (spin up early), circle stop, dpad up/down = rpm +/-50
// dpad left/right = spindexer to the next spot lined up with the transfer
// right stick left/right = turn the spindexer slowly by hand
// hold cross = transfer backwards
public abstract class TeleOp_SimpleBase extends OpMode {

    protected final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final TransferSubsystem transfer = new TransferSubsystem();
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final BallColorSubsystem color = new BallColorSubsystem();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    protected final AimingHelper aiming;

    private boolean facingHive = false; // L1 is turning the robot
    private boolean flywheelOn = false;
    private boolean handSpinning = false;
    private boolean nudging = false;
    private double rpmTrim = 0;
    private String aimMessage = "L1 to face the hive";

    // last loop's buttons so one press = one step
    private boolean lastL1, lastTriangle, lastUp, lastDown, lastLeft, lastRight, lastReady;
    private boolean buzzing = false;
    private final AutoFireGate fireGate = new AutoFireGate();

    protected final ElapsedTime turnTimer = new ElapsedTime();
    private final ElapsedTime buzzTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    protected TeleOp_SimpleBase(boolean isRed) {
        aiming = new AimingHelper(isRed);
    }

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
        localization.init(hardwareMap);
        color.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        spindexer.update();
        telemetry.addData("Alliance", aiming.isRed() ? "RED" : "BLUE");
        telemetry.addLine("put spindexer slot 1 at the intake BEFORE init");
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
        if (gamepad1.back) localization.setPose(startSpot());
        Pose pose = localization.pose();
        // so restarting teleop keeps the position
        if (localization.isConnected()) Auto_TC3.lastPose = pose;
        aiming.pickNearestCell(pose);

        drive(pose);
        runIntake();
        runSpindexer();
        color.update();
        boolean inRange = runFlywheel(pose);

        String waitingFor = waitingFor(pose, inRange);
        boolean ready = waitingFor == null;
        buzz(ready);
        runTransfer(ready);

        String status;
        if (fireGate.isFeeding(getRuntime())) status = ">>> SHOOTING <<<";
        else if (ready) status = shootHeld() ? ">>> SHOOTING <<<" : ">>> READY TO SHOOT, hold R2 <<<";
        else status = (shootHeld() ? "R2 HELD, waiting: " : "NOT READY: ") + waitingFor;
        telemetry.addLine(status + "  |  ball: " + color.getColor());
        telemetry.addData("Aim", aimMessage);
        telemetry.addData("Hive", "%s %s cell, %.0f in away, %.0f deg off", aiming.isRed() ? "red" : "blue",
                aiming.isFarCellUp() ? "far" : "audience", aiming.getDistance(pose), aiming.getRobotTurn(pose));
        telemetry.addData("Flywheel", "%.0f / %.0f rpm, trim %.0f", shooter.getActualRpm(), shooter.getTargetRpm(), rpmTrim);
        showMissing();
        if (spindexer.getProblem() != null) telemetry.addData("Spindexer", spindexer.getProblem());
        telemetry.addData("Color sensor", "hue %.0f, %.1f cm", color.getHue(), color.getDistanceCm());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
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

    //CONTROLLER 1

    private void drive(Pose pose) {
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double turn = deadband(gamepad1.right_stick_x);

        if (gamepad2.left_bumper && !lastL1) {
            if (facingHive) stopFacing("let go");
            else startFacing(pose);
        }
        lastL1 = gamepad2.left_bumper;

        // the driver always wins
        if (facingHive && (forward != 0 || strafe != 0 || turn != 0)) stopFacing("driver took over");

        if (facingHive) faceHive(pose);
        else drivetrain.driveRobotCentric(forward, strafe, turn, gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0);
    }

    private void runIntake() {
        if (gamepad1.right_trigger > 0.1) intake.runActive(getRuntime());
        else if (gamepad1.left_trigger > 0.1) intake.runReverse();
        else intake.stop();
    }

    //CONTROLLER 2

    private void startFacing(Pose pose) {
        flywheelOn = true;
        if (!localization.isConnected()) {
            aimMessage = "NO PINPOINT, driver aims by hand";
            return;
        }
        String why = cantStart(pose);
        if (why != null) {
            aimMessage = why;
            return;
        }
        facingHive = true;
        turnTimer.reset();
    }

    private void stopFacing(String why) {
        facingHive = false;
        drivetrain.stop();
        aimMessage = why + ", L1 to face the hive";
    }

    private void faceHive(Pose pose) {
        boolean linedUp = lineUp(pose);
        if (linedUp) turnTimer.reset();
        aimMessage = linedUp ? "facing the hive" : "lining up";

        String problem = lineUpProblem(pose);
        if (problem != null) stopFacing(problem);
    }

    private void runSpindexer() {
        boolean right = gamepad2.dpad_right;
        boolean left = gamepad2.dpad_left;
        // works while the transfer is running too
        double nudge = deadband(gamepad2.right_stick_x);

        if (nudge != 0) {
            spindexer.spin(nudge * Constants.SPINDEXER_POWER / 2);
        } else if (nudging) {
            // the lined up spots come from the servo angle if we know it
            if (!spindexer.isAligned()) spindexer.zeroHere();
            else spindexer.stop();
        } else if (spindexer.hasPosition()) {
            // one press = next spot lined up with the transfer
            if (right && !lastRight) spindexer.step(1);
            if (left && !lastLeft) spindexer.step(-1);
        } else if (right || left) {
            spindexer.spin(right ? Constants.SPINDEXER_POWER : -Constants.SPINDEXER_POWER);
        } else if (handSpinning) {
            spindexer.spin(0);
        }
        nudging = nudge != 0;
        handSpinning = nudging || (!spindexer.hasPosition() && (right || left));
        lastRight = gamepad2.dpad_right;
        lastLeft = gamepad2.dpad_left;
        spindexer.update();
    }

    // speed comes from the lookup table. false = too close or too far for the table
    private boolean runFlywheel(Pose pose) {
        if (gamepad2.triangle && !lastTriangle) flywheelOn = !flywheelOn;
        if (gamepad2.dpad_up && !lastUp) rpmTrim = Math.min(1000, rpmTrim + 50);
        if (gamepad2.dpad_down && !lastDown) rpmTrim = Math.max(-1000, rpmTrim - 50);
        lastTriangle = gamepad2.triangle;
        lastUp = gamepad2.dpad_up;
        lastDown = gamepad2.dpad_down;
        if (gamepad2.circle) {
            flywheelOn = false;
            if (facingHive) stopFacing("stopped");
        }

        // holding R2 spins up too, even if triangle / L1 didnt
        boolean spinning = flywheelOn || shootHeld();
        double distance = aiming.getShotDistance(pose);
        boolean inRange = fixedRpm() > 0 || !localization.isConnected() || shooter.inRange(distance);
        // runs every loop, so the rpm follows the robot as it moves
        if (!spinning) shooter.stop();
        else if (fixedRpm() > 0) shooter.setRpm(fixedRpm() + rpmTrim);
        else if (localization.isConnected()) shooter.aimAt(distance, rpmTrim);
        else shooter.setRpm(Constants.BASE_SHOOTER_RPM + rpmTrim);
        shooter.update();
        return inRange;
    }

    // null = ready to shoot
    private String waitingFor(Pose pose, boolean inRange) {
        if (!flywheelOn && !shootHeld()) return "flywheel is off, hold R2 (or L1 / triangle)";
        if (!inRange) return "OUT OF RANGE, move";
        if (localization.isConnected() && !inPlace(pose)) return "not facing the hive, press L1";
        if (handSpinning || !spindexer.isSettled()) return "spindexer moving";
        if (!shooter.isReady()) return "spinning up";
        return null;
    }

    // vibrates from the moment its ready until R2 is pressed
    private void buzz(boolean ready) {
        boolean r2 = gamepad2.right_trigger > 0.5;
        if (ready && !lastReady) buzzing = true;
        lastReady = ready;
        if (buzzing && (r2 || !ready)) {
            buzzing = false;
            gamepad2.stopRumble();
        }
        // short ones back to back so it cant get stuck on
        if (buzzing && buzzTimer.seconds() > 0.25) {
            gamepad2.rumble(400);
            buzzTimer.reset();
        }
    }

    // R2 feeds only when ready (each ball runs FEED_SEC so an rpm dip cant stop it halfway)
    // L2 feeds no matter what, cross runs it backwards
    private void runTransfer(boolean ready) {
        boolean autoFeed = fireGate.update(shootHeld(), ready, getRuntime(), TransferSubsystem.FEED_SEC);
        if (autoFeed || gamepad2.left_trigger > 0.5) transfer.runManual(Constants.TRANSFER_POWER);
        else if (gamepad2.cross) transfer.runManual(-Constants.TRANSFER_POWER);
        else transfer.runManual(0);
    }

    private boolean shootHeld() {
        return gamepad2.right_trigger > 0.5;
    }

    //TeleOp_ShootSpot swaps these out

    // null = ok to start
    protected String cantStart(Pose pose) {
        return null;
    }

    // moves toward lined up, true once there
    protected boolean lineUp(Pose pose) {
        double off = aiming.getRobotTurn(pose); // + = hive is to the left
        boolean linedUp = Math.abs(off) <= Constants.HIVE_AIM_DEG;
        double power = 0;
        if (!linedUp) {
            power = Math.max(Constants.HIVE_TURN_MIN_POWER, Math.min(Constants.AIM_MAX_POWER, Math.abs(off) * Constants.AIM_KP));
        }
        // turning right is + on the drivetrain
        drivetrain.driveRobotCentric(0, 0, -Math.signum(off) * power, 1.0);
        return linedUp;
    }

    // null = keep going. wheels are probably backwards if it cant line up
    protected String lineUpProblem(Pose pose) {
        return turnTimer.seconds() > Constants.AIM_TIMEOUT_SEC ? "COULDNT LINE UP" : null;
    }

    // close enough to shoot
    protected boolean inPlace(Pose pose) {
        return Math.abs(aiming.getRobotTurn(pose)) <= Constants.HIVE_READY_DEG;
    }

    // 0 = use the lookup table
    protected double fixedRpm() {
        return 0;
    }

    private Pose startSpot() {
        double[] s = Constants.TELEOP_START;
        return new Pose(s[0], s[1], Math.toRadians(s[2]));
    }

    // small stick drift counts as 0
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // warn about anything not in the config or not set up
    private void showMissing() {
        if (!drivetrain.isConnected()) telemetry.addLine("MISSING: " + drivetrain.missingMotors());
        if (!localization.isConnected()) telemetry.addLine("MISSING: pinpoint (L1 wont turn the robot)");
        if (!intake.isConnected()) telemetry.addLine("MISSING: intake motor");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: transfer motor");
        if (!spindexer.isConnected()) telemetry.addLine("MISSING: a spindexer servo");
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
    }
}
