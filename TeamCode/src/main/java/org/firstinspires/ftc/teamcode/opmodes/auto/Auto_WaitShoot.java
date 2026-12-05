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

// wait 8 s, shoot the 4 preloads from the start spot at WAIT_SHOOT_RPM,
// then back up 12 in, turn left 90, go forward 20 in
// per ball: transfer spins + servo pushes in for 0.8 s, open, spindexer runs a short pulse (WAIT_SHOOT_SPINDEX_SEC)
// INIT on controller 1: X = blue, B = red, dpad left = audience wall, dpad right = far wall
// all the times and powers live in Constants under //AUTO WAIT SHOOT
@Autonomous(name = "Auto_WaitShoot", group = "Autonomous")
public class Auto_WaitShoot extends OpMode {

    //SUBSYSTEMS
    // all hardware goes through these, the opmode never touches a motor itself
    private final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem(); // 4 wheels
    private final LocalizationSubsystem localization = new LocalizationSubsystem(); // pinpoint, tells us where we are
    private final ShooterSubsystem shooter = new ShooterSubsystem(); // flywheel
    private final TransferSubsystem transfer = new TransferSubsystem(); // motor + servo that push the ball into the flywheel
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem(); // 4 slot wheel that holds the balls
    private final AimingHelper aiming = new AimingHelper(true); // math for how far the hive cell is
    private final DriveToSpot driver = new DriveToSpot(); // drives to a spot with the pinpoint

    //STEPS
    // the auto goes through these in order, one at a time
    // WAIT = sit still 8 s, SPIN_UP = wait for flywheel speed, PUSH = shoot a ball,
    // OPEN = let the servo open, SPINDEX = turn the next ball up,
    // BACK = reverse 12 in, TURN = turn left 90, FORWARD = drive 20 in, DONE = nothing left
    private enum State { WAIT, SPIN_UP, PUSH, OPEN, SPINDEX, BACK, TURN, FORWARD, DONE }
    private State state = State.WAIT;

    // the way the robot should face while driving after shooting (radians)
    private double holdHeading = 0;

    //SETTINGS AND COUNTERS
    private boolean isRed = true; // picked in INIT, red by default
    private boolean far = false; // false = audience wall start, true = far wall
    private Pose startPose; // where the robot was put down
    private int ballsShot = 0; // goes up by 1 after each push
    private double distance = 0; // inches to the hive cell, picks the rpm
    private String note = ""; // why it stopped, shows on the screen
    private final ElapsedTime matchTimer = new ElapsedTime(); // time since START
    private final ElapsedTime stepTimer = new ElapsedTime(); // time since the current step started
    private final ElapsedTime loopTimer = new ElapsedTime(); // how long each loop takes

    // runs once when INIT is pressed
    @Override
    public void init() {
        // bulk reads, reads every sensor on a hub at once so loops are faster
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        // find all the hardware. missing stuff doesnt crash, it just shows MISSING
        drivetrain.init(hardwareMap);
        localization.init(hardwareMap);
        shooter.init(hardwareMap);
        transfer.init(hardwareMap); // opens it
        spindexer.init(hardwareMap);
    }

    // runs over and over after INIT until START is pressed
    @Override
    public void init_loop() {
        // pick alliance and which wall we start on
        if (gamepad1.x) isRed = false;
        if (gamepad1.b) isRed = true;
        if (gamepad1.dpad_left) far = false;
        if (gamepad1.dpad_right) far = true;

        // what the driver sees before the match
        telemetry.addData("Auto", "%s, %s wall start", isRed ? "RED" : "BLUE", far ? "FAR" : "AUDIENCE");
        telemetry.addLine("X = blue, B = red, dpad left = audience, dpad right = far");
        telemetry.addLine("back touching the wall, front facing the hive, a ball lined up with the transfer");
        // warnings if something isnt plugged in or isnt in the config
        if (!localization.isConnected()) telemetry.addLine("NO PINPOINT, still shoots, drives forward by time");
        if (!drivetrain.isConnected()) telemetry.addLine("MISSING: " + drivetrain.missingMotors());
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: " + Constants.TRANSFER_MOTOR_NAME);
        if (!spindexer.isConnected()) telemetry.addLine("MISSING: a spindexer servo");
        telemetry.update();
    }

    // runs once when START is pressed
    @Override
    public void start() {
        // start spot for the picked alliance and wall (blue and far are mirrored from red audience)
        Pose spot = DriveToSpot.spot(isRed, far, Constants.SHOOT_START);
        // front faces the hive. audience wall = 90 deg, far wall = 270 deg
        startPose = new Pose(spot.x(), spot.y(), Math.toRadians(far ? 270 : 90));
        // tell the pinpoint thats where we are
        localization.setPose(startPose);

        // the cell on our side. if its down at the start aim at the other one
        aiming.setAlliance(isRed);
        if (aiming.isFarCellUp() != far) aiming.hiveTipped();

        // robot doesnt move while shooting so the distance never changes
        distance = aiming.getDistance(startPose);
        // WAIT_SHOOT_RPM every shot. set it to 0 to go back to the lut
        if (Constants.WAIT_SHOOT_RPM > 0) shooter.setRpm(Constants.WAIT_SHOOT_RPM);
        else shooter.aimAt(distance); // lut picks the rpm for this distance
        // flywheel starts spinning now so its fast by the time the wait is over
        matchTimer.reset();
        next(State.WAIT);
    }

    // runs over and over until the auto ends
    @Override
    public void loop() {
        // read the pinpoint. no pinpoint = pretend we're still at the start
        localization.update();
        Pose pose = localization.isConnected() ? localization.pose() : startPose;
        // counts how many loops the flywheel has been at speed
        shooter.update();

        switch (state) {
            case WAIT:
                // flywheel spins up while we wait
                if (matchTimer.seconds() >= Constants.WAIT_SHOOT_WAIT_SEC) next(State.SPIN_UP);
                break;

            case SPIN_UP:
                // shoot when its at speed, or anyway after a while
                if (shooter.isReady() || stepTimer.seconds() >= Constants.TC3_READY_TIMEOUT_SEC) {
                    // servo pushes in and transfer spins at the same time
                    transfer.setClosed(true);
                    transfer.runManual(Constants.TRANSFER_POWER);
                    next(State.PUSH);
                }
                break;

            case PUSH:
                // hold the push for 0.8 s so the ball makes it into the flywheel
                if (stepTimer.seconds() >= Constants.WAIT_SHOOT_PUSH_SEC) {
                    // transfer off and servo back to where it started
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
                        // all 4 shot, start backing up
                        startBack(pose);
                    } else {
                        // more balls left, turn the spindexer to bring the next one up
                        spindexer.spin(Constants.WAIT_SHOOT_SPINDEX_POWER);
                        next(State.SPINDEX);
                    }
                }
                break;

            case SPINDEX:
                // spindexer runs by time, no sensor
                if (stepTimer.seconds() >= Constants.WAIT_SHOOT_SPINDEX_SEC) {
                    spindexer.spin(0);
                    // back to waiting for speed, then the next shot
                    next(State.SPIN_UP);
                }
                break;

            case BACK:
            case TURN:
            case FORWARD:
                // all 3 moves use the same driving code
                driveLeg(pose);
                break;

            case DONE:
                // everything is stopped, just wait for the auto to end
                break;
        }

        // teleop can start from where auto left off
        Auto_TC3.lastPose = pose;

        // what the driver sees during the auto
        telemetry.addData("State", state);
        telemetry.addData("Balls shot", ballsShot);
        telemetry.addData("Parking", parkStatus());
        telemetry.addData("Note", note);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        // during the moves: how far off the way it should face, + = should turn left
        if (state == State.BACK || state == State.TURN || state == State.FORWARD) {
            telemetry.addData("Heading off", "%.0f deg", headingOff(pose));
        }
        // out of range only matters when using the lut (WAIT_SHOOT_RPM 0)
        telemetry.addData("Distance", "%.1f in%s", distance,
                Constants.WAIT_SHOOT_RPM > 0 || shooter.inRange(distance) ? "" : " OUT OF TABLE RANGE");
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", shooter.getActualRpm(), shooter.getTargetRpm());
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    // done shooting, start backing up 12 in
    private void startBack(Pose pose) {
        // shooting is over so turn it all off
        shooter.stop();
        transfer.stop();
        spindexer.stop();
        // keep facing the way we shot while backing up
        holdHeading = pose.heading();
        startLeg(pose, -Constants.WAIT_SHOOT_BACK_IN, State.BACK);
    }

    // drive to a spot this many inches ahead of the robot (- = behind it)
    private void startLeg(Pose pose, double inches, State s) {
        driver.start(pose, new Pose(pose.x() + inches * Math.cos(holdHeading),
                pose.y() + inches * Math.sin(holdHeading)));
        next(s);
    }

    // done with one move, start the next one
    private void nextLeg(Pose pose) {
        if (state == State.BACK) {
            // turn in place to the new heading
            holdHeading += Math.toRadians(Constants.WAIT_SHOOT_TURN_DEG);
            drivetrain.stop();
            next(State.TURN);
        } else if (state == State.TURN) {
            startLeg(pose, Constants.WAIT_SHOOT_FORWARD_IN, State.FORWARD);
        } else {
            finish(note.isEmpty() ? "done" : note);
        }
    }

    // called every loop while backing up, turning or going forward
    private void driveLeg(Pose pose) {
        // no pinpoint = just drive by time
        if (!localization.isConnected()) {
            driveBlind(pose);
            return;
        }
        double turnDeg = headingOff(pose);
        boolean there;
        if (state == State.TURN) {
            // just spin, only the angle matters (pinpoint x y can wander while turning)
            there = Math.abs(turnDeg) <= Constants.HIVE_AIM_DEG;
            if (there) {
                drivetrain.stop();
            } else {
                // + turnDeg = turn left = rotate -
                double power = Math.max(Constants.WAIT_SHOOT_TURN_MIN_POWER,
                        Math.min(Constants.AIM_MAX_POWER, Math.abs(turnDeg) * Constants.AIM_KP));
                drivetrain.driveRobotCentric(0, 0, -Math.signum(turnDeg) * power, 1.0);
            }
        } else {
            // drive toward the spot and keep facing holdHeading, true once both are done
            there = driver.drive(drivetrain, pose, turnDeg);
        }
        // getting farther away = wheels or pinpoint are backwards, stop before it goes anywhere bad
        if (state != State.TURN && driver.goingWrongWay(pose)) {
            finish("WRONG WAY in " + state + ", check wheels and pinpoint");
        } else if (there) {
            nextLeg(pose);
        } else if (stepTimer.seconds() > Constants.SPOT_TIMEOUT_SEC) {
            // stuck on something (like the wall), skip to the next move
            note = state + " took too long, skipped";
            nextLeg(pose);
        }
    }

    // how far we are from facing holdHeading in degrees, + = need to turn left
    private double headingOff(Pose pose) {
        double off = holdHeading - pose.heading();
        return Math.toDegrees(Math.atan2(Math.sin(off), Math.cos(off)));
    }

    // no pinpoint: each move runs for a set time
    private void driveBlind(Pose pose) {
        double p = Constants.WAIT_SHOOT_BLIND_POWER;
        double sec;
        if (state == State.BACK) {
            drivetrain.driveRobotCentric(-p, 0, 0, 1.0);
            sec = Constants.WAIT_SHOOT_BACK_IN * Constants.WAIT_SHOOT_BLIND_SEC_PER_IN;
        } else if (state == State.TURN) {
            // rotate - = left
            drivetrain.driveRobotCentric(0, 0, -p * Math.signum(Constants.WAIT_SHOOT_TURN_DEG), 1.0);
            sec = Constants.WAIT_SHOOT_BLIND_TURN_SEC;
        } else {
            drivetrain.driveRobotCentric(p, 0, 0, 1.0);
            sec = Constants.WAIT_SHOOT_FORWARD_IN * Constants.WAIT_SHOOT_BLIND_SEC_PER_IN;
        }
        if (stepTimer.seconds() >= sec) {
            note = "drove by time";
            nextLeg(pose);
        }
    }

    // one line for the screen: which parking move its on, or if its parked
    private String parkStatus() {
        switch (state) {
            case BACK:
                return String.format("1/3 backing up %.0f in", Constants.WAIT_SHOOT_BACK_IN);
            case TURN:
                return String.format("2/3 turning left %.0f deg", Constants.WAIT_SHOOT_TURN_DEG);
            case FORWARD:
                return String.format("3/3 forward %.0f in", Constants.WAIT_SHOOT_FORWARD_IN);
            case DONE:
                if (note.startsWith("WRONG WAY")) return "STOPPED, not parked";
                if (note.contains("skipped")) return "PARKED? a move got skipped";
                return "PARKED";
            default:
                return "not yet, still shooting";
        }
    }

        // go to the next step and restart its timer
    private void next(State s) {
        state = s;
        stepTimer.reset();
    }

    // stop everything and say why
    private void finish(String why) {
        note = why;
        state = State.DONE;
        drivetrain.stop();
        transfer.stop();
        spindexer.stop();
        shooter.stop();
    }

    // runs when the auto ends or stop is pressed, makes sure nothing keeps moving
    @Override
    public void stop() {
        drivetrain.stop();
        transfer.stop();
        spindexer.stop();
        shooter.stop();
    }
}
