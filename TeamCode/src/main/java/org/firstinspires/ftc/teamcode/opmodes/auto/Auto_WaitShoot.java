package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.DriveToSpot;

// wait 8 s, shoot the 4 preloads from the start spot (lut rpm), then drive forward 8 in
// per ball: transfer spins + servo pushes in for 0.8 s, open, spindexer runs 0.18 s
// INIT on controller 1: X = blue, B = red, dpad left = audience wall, dpad right = far wall
@Autonomous(name = "Auto_WaitShoot", group = "Autonomous")
public class Auto_WaitShoot extends OpMode {

    private final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final TransferSubsystem transfer = new TransferSubsystem();
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem();
    private final AimingHelper aiming = new AimingHelper(true);
    private final DriveToSpot driver = new DriveToSpot();

    private enum State { WAIT, SPIN_UP, PUSH, OPEN, SPINDEX, FORWARD, DONE }
    private State state = State.WAIT;

    private boolean isRed = true;
    private boolean far = false;
    private Pose startPose;
    private int ballsShot = 0;
    private double distance = 0;
    private String note = "";
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drivetrain.init(hardwareMap);
        localization.init(hardwareMap);
        shooter.init(hardwareMap);
        transfer.init(hardwareMap); // opens it
        spindexer.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) isRed = false;
        if (gamepad1.b) isRed = true;
        if (gamepad1.dpad_left) far = false;
        if (gamepad1.dpad_right) far = true;

        telemetry.addData("Auto", "%s, %s wall start", isRed ? "RED" : "BLUE", far ? "FAR" : "AUDIENCE");
        telemetry.addLine("X = blue, B = red, dpad left = audience, dpad right = far");
        telemetry.addLine("back touching the wall, front facing the hive, a ball lined up with the transfer");
        if (!localization.isConnected()) telemetry.addLine("NO PINPOINT, still shoots, drives forward by time");
        if (!drivetrain.isConnected()) telemetry.addLine("MISSING: " + drivetrain.missingMotors());
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: " + Constants.TRANSFER_MOTOR_NAME);
        if (!spindexer.isConnected()) telemetry.addLine("MISSING: a spindexer servo");
        telemetry.update();
    }

    @Override
    public void start() {
        Pose spot = DriveToSpot.spot(isRed, far, Constants.SHOOT_START);
        startPose = new Pose(spot.x(), spot.y(), Math.toRadians(far ? 270 : 90));
        localization.setPose(startPose);

        // the cell on our side. if its down at the start aim at the other one
        aiming.setAlliance(isRed);
        if (aiming.isFarCellUp() != far) aiming.hiveTipped();

        // robot doesnt move while shooting so the distance never changes
        distance = aiming.getDistance(startPose);
        if (Constants.SPOT_RPM > 0) shooter.setRpm(Constants.SPOT_RPM);
        else shooter.aimAt(distance);
        matchTimer.reset();
        next(State.WAIT);
    }

    @Override
    public void loop() {
        localization.update();
        Pose pose = localization.isConnected() ? localization.pose() : startPose;
        shooter.update();

        switch (state) {
            case WAIT:
                // flywheel spins up while we wait
                if (matchTimer.seconds() >= Constants.WAIT_SHOOT_WAIT_SEC) next(State.SPIN_UP);
                break;

            case SPIN_UP:
                // shoot when its at speed, or anyway after a while
                if (shooter.isReady() || stepTimer.seconds() >= Constants.TC3_READY_TIMEOUT_SEC) {
                    transfer.setClosed(true);
                    transfer.runManual(Constants.TRANSFER_POWER);
                    next(State.PUSH);
                }
                break;

            case PUSH:
                if (stepTimer.seconds() >= Constants.WAIT_SHOOT_PUSH_SEC) {
                    transfer.runManual(0);
                    transfer.setClosed(false);
                    ballsShot++;
                    next(State.OPEN);
                }
                break;

            case OPEN:
                // give the servo time to get out of the way before the spindexer turns
                if (stepTimer.seconds() >= Constants.TRANSFER_OPEN_SEC) {
                    if (ballsShot >= Constants.SPINDEXER_SLOTS) {
                        startForward(pose);
                    } else {
                        spindexer.spin(Constants.WAIT_SHOOT_SPINDEX_POWER);
                        next(State.SPINDEX);
                    }
                }
                break;

            case SPINDEX:
                if (stepTimer.seconds() >= Constants.WAIT_SHOOT_SPINDEX_SEC) {
                    spindexer.spin(0);
                    next(State.SPIN_UP);
                }
                break;

            case FORWARD:
                driveForward(pose);
                break;

            case DONE:
                break;
        }

        Auto_TC3.lastPose = pose;

        telemetry.addData("State", state);
        telemetry.addData("Balls shot", ballsShot);
        telemetry.addData("Note", note);
        telemetry.addData("Distance", "%.1f in%s", distance,
                shooter.inRange(distance) ? "" : " OUT OF TABLE RANGE");
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", shooter.getActualRpm(), shooter.getTargetRpm());
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    // done shooting, 8 in the way the front points
    private void startForward(Pose pose) {
        shooter.stop();
        transfer.stop();
        spindexer.stop();
        double h = pose.heading();
        driver.start(pose, new Pose(pose.x() + Constants.WAIT_SHOOT_FORWARD_IN * Math.cos(h),
                pose.y() + Constants.WAIT_SHOOT_FORWARD_IN * Math.sin(h)));
        next(State.FORWARD);
    }

    private void driveForward(Pose pose) {
        // no pinpoint = just drive by time
        if (!localization.isConnected()) {
            drivetrain.driveRobotCentric(Constants.WAIT_SHOOT_FORWARD_BLIND_POWER, 0, 0, 1.0);
            if (stepTimer.seconds() >= Constants.WAIT_SHOOT_FORWARD_BLIND_SEC) finish("drove forward by time");
            return;
        }
        boolean there = driver.drive(drivetrain, pose, 0);
        if (driver.goingWrongWay(pose)) finish("WRONG WAY, check wheels and pinpoint");
        else if (there) finish("done");
        else if (stepTimer.seconds() > Constants.SPOT_TIMEOUT_SEC) finish("took too long, stopped");
    }

    private void next(State s) {
        state = s;
        stepTimer.reset();
    }

    private void finish(String why) {
        note = why;
        state = State.DONE;
        drivetrain.stop();
        transfer.stop();
        spindexer.stop();
        shooter.stop();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        transfer.stop();
        spindexer.stop();
        shooter.stop();
    }
}
