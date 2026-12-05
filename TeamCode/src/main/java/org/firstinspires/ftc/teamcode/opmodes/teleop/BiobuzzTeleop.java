package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.auto.Auto_TC3;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightServoSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.Constants;

import java.util.List;

// the match teleop. arya's buttons, wired to the lookup table shooter and pedro pose
// INIT (gamepad1): X = blue, B = red
// gamepad1: sticks drive, RB slow, options = reset heading
// gamepad2: LT intake, LB spit, dpad L/R slot, B auto aim (or hold RT)
//           A flywheel, hold RB = spin up for this distance + shoot when ready, left stick click force shoot
//           X/Y flywheel gap, dpad U/D hood, back = our hive tipped
@TeleOp(name = "Biobuzz Custom TeleOp Master", group = "Competition")
public class BiobuzzTeleop extends LinearOpMode {

    private boolean autoAimActive = false;
    private boolean flywheelOn = false;
    private boolean lastBState = false;
    private boolean lastAState = false;
    private boolean lastDpadRight = false;
    private boolean lastDpadLeft = false;
    private boolean lastOptions = false;
    private boolean lastBack = false;
    private boolean lastShooterReady = false;

    private final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final TurretSubsystem turret = new TurretSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem();
    private final TransferSubsystem transfer = new TransferSubsystem();
    private final AimingHelper aiming = new AimingHelper(true);

    @Override
    public void runOpMode() {

        // Bulk reads: one hub read per loop instead of one per sensor/encoder call. Faster loops.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        drivetrain.init(hardwareMap);
        localization.init(hardwareMap);
        shooter.init(hardwareMap);
        turret.init(hardwareMap);
        intake.init(hardwareMap);
        transfer.init(hardwareMap);   // before the spindexer, so the grip is open before it turns
        spindexer.init(hardwareMap);
        turret.center();

        // camera servo is optional
        LimelightServoSubsystem limelightTilt = null;
        if (hardwareMap.tryGet(com.qualcomm.robotcore.hardware.Servo.class, "limelight_servo") != null) {
            limelightTilt = new LimelightServoSubsystem(hardwareMap);
        }

        // pick alliance while waiting
        boolean isRed = true;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) isRed = false;
            if (gamepad1.b) isRed = true;
            telemetry.addData("Alliance", isRed ? "RED (X = blue)" : "BLUE (B = red)");
            showMissing();
            telemetry.addLine("keep the robot still until start");
            telemetry.update();
        }
        if (isStopRequested()) return;

        aiming.setAlliance(isRed);

        // the way "away from the driver" points on the field
        double driverForward = isRed ? 0 : Math.PI;

        // start where auto left us, or the default spot if no auto ran
        Pose start = Auto_TC3.lastPose;
        if (start == null) {
            double[] s = Constants.TELEOP_START;
            start = new Pose(s[0], s[1], Math.toRadians(s[2]));
        }
        localization.setPose(start);

        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            localization.update();
            Pose pose = localization.pose();

            // DRIVER 1: FIELD-CENTRIC MECANUM DRIVE
            double forward = deadband(-gamepad1.left_stick_y);
            double strafe = deadband(gamepad1.left_stick_x);
            double rotate = deadband(gamepad1.right_stick_x);

            // Heading reset: point the robot away from the driver and press. keeps X/Y
            boolean options = gamepad1.options || gamepad1.back;
            if (options && !lastOptions) {
                pose = new Pose(pose.x(), pose.y(), driverForward);
                localization.setPose(pose);
                gamepad1.rumble(200);
            }
            lastOptions = options;

            double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
            // no pinpoint = robot centric so you can still drive
            if (localization.isConnected()) {
                drivetrain.driveFieldCentric(forward, strafe, rotate, pose.heading() - driverForward, speed);
            } else {
                drivetrain.driveRobotCentric(forward, strafe, rotate, speed);
            }

            // OPERATOR 2: SPINDEXER SLOT (d-pad right = next, left = previous)
            if (!transfer.isBusy()) {
                if (gamepad2.dpad_right && !lastDpadRight) spindexer.next();
                if (gamepad2.dpad_left && !lastDpadLeft) spindexer.previous();
            }
            lastDpadRight = gamepad2.dpad_right;
            lastDpadLeft = gamepad2.dpad_left;

            // OPERATOR 2: INTAKE (pauses while the spindexer is moving or a ball is being shot)
            boolean spindexerStill = !spindexer.isConnected() || spindexer.isSettled();
            if (gamepad2.left_trigger > 0.1 && !transfer.isBusy() && spindexerStill) {
                intake.runActive(getRuntime());
            } else if (gamepad2.left_bumper) {
                intake.runReverse();
            } else {
                intake.stop();
            }

            // our hive tipped, aim at the other cell
            if (gamepad2.back && !lastBack) {
                aiming.hiveTipped();
                gamepad2.rumble(200);
            }
            lastBack = gamepad2.back;

            // OPERATOR 2: TURRET AUTO-AIMING
            if (gamepad2.b && !lastBState) {
                autoAimActive = !autoAimActive;
            }
            lastBState = gamepad2.b;

            boolean wantAim = autoAimActive || gamepad2.right_trigger > 0.1;
            // cant auto aim without knowing where we are
            boolean tracking = wantAim && localization.isConnected();
            double distance = aiming.getShotDistance(pose);

            if (tracking) {
                turret.setAngle(aiming.getTurretAngle(pose));
            } else {
                // stick right = turret right (+ is left)
                turret.setAngle(-deadband(gamepad2.right_stick_x) * Constants.TURRET_MANUAL_DEG);
            }

            // Hood + camera tilt. NOTE: the RPM table only works at the hood spot it was measured at
            if (gamepad2.dpad_up) {
                shooter.setHoodPosition(Constants.HOOD_UP_POS);
                if (limelightTilt != null) limelightTilt.servoUp();
            } else if (gamepad2.dpad_down) {
                shooter.setHoodPosition(Constants.HOOD_DOWN_POS);
                if (limelightTilt != null) limelightTilt.servoDown();
            }

            // OPERATOR 2: FLYWHEEL GAP (also picks which rpm table we use)
            // POLLEN ONLY: delete these 5 lines
            if (gamepad2.x) {
                shooter.setNectar(true);
            } else if (gamepad2.y) {
                shooter.setNectar(false);
            }

            // OPERATOR 2: FLYWHEEL (A toggles it)
            if (gamepad2.a && !lastAState) {
                flywheelOn = !flywheelOn;
            }
            lastAState = gamepad2.a;

            // holding RB spins the wheel up even if A left it off
            boolean holdFire = gamepad2.right_bumper;
            boolean spinning = flywheelOn || holdFire;
            // rpm from the table when we know where we are (auto aim, or holding RB)
            boolean byDistance = localization.isConnected() && (tracking || holdFire);

            if (!spinning) {
                shooter.stop();
            } else if (byDistance) {
                shooter.aimAt(distance);
            } else {
                shooter.setRpm(Constants.BASE_SHOOTER_RPM);
            }
            shooter.update();

            // a table shot has to be in range, and when aiming the turret has to be there
            boolean goodAim = (!byDistance || shooter.inRange(distance))
                    && (!tracking || (turret.isReachable() && turret.isSettled()));
            boolean shooterReady = spinning && shooter.isReadyToFire() && goodAim;

            if (shooterReady && !lastShooterReady) {
                gamepad2.rumble(150);
            }
            lastShooterReady = shooterReady;

            // OPERATOR 2: FEED. Hold RB = spin up for this distance, feed only once isReadyToFire.
            // Hold LEFT STICK CLICK = force feed (skips the RPM/aim check), needs the wheel spinning (A or RB),
            // so a feed never starts into a stopped wheel.
            boolean forceFeed = gamepad2.left_stick_button && spinning;
            boolean wantFeed = forceFeed || holdFire;
            transfer.update(spindexer, wantFeed, forceFeed || shooterReady);

            // Not shooting: hold the selected slot at the intake.
            if (!transfer.isBusy() && !wantFeed) {
                spindexer.goToIntake();
            }
            spindexer.update(); // stops the spindexer when its move is done

            // TELEMETRY
            showMissing();
            telemetry.addData("Alliance", "%s | %s cell up", isRed ? "red" : "blue",
                    aiming.isFarCellUp() ? "far" : "audience");
            telemetry.addData("Aim", tracking
                    ? String.format("TRACKING %.1f in%s%s", distance,
                            shooter.inRange(distance) ? "" : " | OUT OF RANGE",
                            turret.isReachable() ? "" : " | TURRET CANT REACH")
                    : (wantAim ? "NO PINPOINT, manual" : "manual"));
            telemetry.addData("Shooter", shooterReady ? "READY TO FIRE" : (spinning ? "SPINNING UP..." : "OFF"));
            telemetry.addData("Shooter RPM", "%.0f (target %.0f) %s", shooter.getActualRpm(), shooter.getTargetRpm(),
                    shooter.isNectar() ? "NECTAR" : "POLLEN");
            telemetry.addData("Transfer", "%s%s | Slot %d", transfer.getState(),
                    forceFeed ? " (FORCED)" : "", spindexer.getSlot() + 1);
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Loop", "%.0f ms", loopTimer.milliseconds());
            loopTimer.reset();
            telemetry.update();
        }

        // Leave everything off when the OpMode ends.
        shooter.stop();
        intake.stop();
        transfer.stop();
        spindexer.stop();
        drivetrain.stop();
    }

    // small stick drift counts as 0
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // warn about anything not in the config
    private void showMissing() {
        if (!localization.isConnected()) telemetry.addLine("MISSING: pinpoint (no field centric, no auto aim)");
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
        if (!turret.isConnected()) telemetry.addLine("MISSING: turret servo");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: transfer motor");
        if (!spindexer.isConnected()) telemetry.addLine("MISSING: a spindexer servo");
    }
}
