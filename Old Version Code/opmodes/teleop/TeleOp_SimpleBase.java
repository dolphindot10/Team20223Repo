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
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.Constants;

// shared by TeleOp_SimpleRed and TeleOp_SimpleBlue
//
// pollen only
// CONTROLLER 1 (driver, logitech, switch on the back on X)
// left stick drive/strafe, right stick turn, RB slow, RT intake in, LT intake out
// back = robot is on the start spot
//
// CONTROLLER 2 (shooter, ps5)
// L1 auto aim is turned off (commented out in drive), the driver aims
// hold R2 = transfer motor, works any time. controller vibrates when its READY until you press it
// square = transfer servo open/closed
// triangle = shooter on/off, rpm comes from the LUT for how far we are. circle stop, dpad up/down = rpm +/-50
// R1 / L2 = spindexer to the next / last spot lined up with the transfer
// dpad left/right = turret 8 deg per press, hold to keep going. off until the first press
// right stick left/right = turn the spindexer slowly by hand
// hold cross = transfer backwards
public abstract class  TeleOp_SimpleBase extends OpMode {

    protected final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final TransferSubsystem transfer = new TransferSubsystem();
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem();
    private final TurretSubsystem turret = new TurretSubsystem();
    private boolean turretOn = false; // servo gets no signal until the first press
    private double turretDeg = 0;
    private final ElapsedTime turretTimer = new ElapsedTime();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final BallColorSubsystem color = new BallColorSubsystem();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    protected final AimingHelper aiming;

    private boolean facingHive = false; // L1 is turning the robot
    private boolean flywheelOn = false;
    private boolean handSpinning = false;
    private boolean nudging = false;
    private double rpmTrim = 0;
    private String aimMessage = "auto aim off, driver aims";

    // last loop's buttons so one press = one step
    private boolean lastTurretLeft, lastTurretRight;
    private boolean lastL1, lastTriangle, lastUp, lastDown, lastLeft, lastRight, lastReady, lastSquare;
    private boolean buzzing = false;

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
        turret.init(hardwareMap); // doesnt move it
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
        runTurret();
        color.update();
        boolean inRange = runFlywheel(pose);

        String waitingFor = waitingFor(pose, inRange);
        boolean ready = waitingFor == null;
        buzz(ready);
        runTransfer();

        telemetry.addLine((ready ? ">>> READY TO SHOOT, hold R2 <<<" : "NOT READY: " + waitingFor)
                + "  |  ball: " + color.getColor());
        telemetry.addData("Aim", aimMessage);
        telemetry.addData("Turret (dpad L/R)", turret.isConnected() ? (turretOn ? String.format("%.0f deg (+ = left)", turretDeg) : "off, first press moves it") : "NOT IN CONFIG");
        telemetry.addData("Transfer servo (square)", transfer.isClosed() ? "CLOSED" : "open");
        telemetry.addData("Hive", "%s %s cell, %.0f in away, %.0f deg off", aiming.isRed() ? "red" : "blue",
                aiming.isFarCellUp() ? "far" : "audience", aiming.getDistance(pose), aiming.getRobotTurn(pose));
        telemetry.addData("Flywheel", "%.0f / %.0f rpm, trim %.0f", shooter.getActualRpm(), shooter.getTargetRpm(), rpmTrim);
        telemetry.addData("LUT", "%.0f in away -> %.0f rpm%s", aiming.getDistance(pose), shooter.getTableRpm(aiming.getDistance(pose)),
                shooter.inRange(aiming.getDistance(pose)) ? "" : "  OUT OF RANGE");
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

        // AUTO AIM OFF (Vish 2026-12-05), the driver aims. take the // off to bring L1 back
        // if (gamepad2.left_bumper && !lastL1) {
        //     if (facingHive) stopFacing("let go");
        //     else startFacing(pose);
        // }
        // lastL1 = gamepad2.left_bumper;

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
        boolean right = gamepad2.right_bumper;
        boolean left = gamepad2.left_trigger > 0.5;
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
        lastRight = right;
        lastLeft = left;
        spindexer.update();
    }

    // small turret adjustments, + = left
    private void runTurret() {
        boolean left = gamepad2.dpad_left;
        boolean right = gamepad2.dpad_right;
        if (!left && !right) return;
        // first press right away, then again every so often while held
        boolean firstPress = !lastTurretLeft && !lastTurretRight;
        lastTurretLeft = left;
        lastTurretRight = right;
        if (!firstPress && turretTimer.seconds() < Constants.TURRET_REPEAT_SEC) return;

        turretDeg += left ? Constants.TURRET_STEP_DEG : -Constants.TURRET_STEP_DEG;
        turretDeg = Math.max(Constants.TURRET_MIN_DEG, Math.min(Constants.TURRET_MAX_DEG, turretDeg));
        turret.setAngle(turretDeg);
        turretOn = true;
        turretTimer.reset();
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

        double distance = aiming.getDistance(pose);
        boolean inRange = fixedRpm() > 0 || !localization.isConnected() || shooter.inRange(distance);
        if (!flywheelOn) shooter.stop();
        else if (fixedRpm() > 0) shooter.setRpm(fixedRpm() + rpmTrim);
        else if (localization.isConnected()) shooter.aimAt(distance, rpmTrim);
        else shooter.setRpm(Constants.BASE_SHOOTER_RPM + rpmTrim);
        shooter.update();
        return inRange;
    }

    // null = ready to shoot
    private String waitingFor(Pose pose, boolean inRange) {
        if (!flywheelOn) return "shooter is off, press triangle";
        if (!inRange) return "OUT OF RANGE, move";
        if (localization.isConnected() && !inPlace(pose)) return "not facing the hive, turn to it";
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

    private void runTransfer() {
        // square flips the servo, the motor doesnt touch it
        if (gamepad2.square && !lastSquare) transfer.setClosed(!transfer.isClosed());
        lastSquare = gamepad2.square;

        if (gamepad2.right_trigger > 0.5) transfer.runManual(Constants.TRANSFER_POWER);
        else if (gamepad2.cross) transfer.runManual(-Constants.TRANSFER_POWER);
        else transfer.runManual(0);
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
        if (!localization.isConnected()) telemetry.addLine("MISSING: pinpoint (shooter uses the base rpm, not the LUT)");
        if (!intake.isConnected()) telemetry.addLine("MISSING: intake motor");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: transfer motor");
        if (!spindexer.isConnected()) telemetry.addLine("MISSING: a spindexer servo");
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
    }
}
