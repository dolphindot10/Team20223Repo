package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.DriveToSpot;

// copy of Auto_WaitShoot but parks with the pedro visualizer paths
// wait 8 s, shoot the 4 preloads at WAIT_SHOOT_RPM, then path 1 and path 2 with pedro
// RED ONLY, start = tile in front of the hive, back touching the wall, front facing the hive
// a path that goes through the hive gets skipped (robot just stays put after shooting)
// all the numbers live in Constants under //AUTO WAIT SHOOT and //AUTO WAIT SHOOT PATH
@Autonomous(name = "Auto_WaitShootPath", group = "Autonomous")
public class Auto_WaitShootPath extends OpMode {

    //SUBSYSTEMS
    private final ShooterSubsystem shooter = new ShooterSubsystem(); // flywheel
    private final TransferSubsystem transfer = new TransferSubsystem(); // motor + servo that push the ball into the flywheel
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem(); // 4 slot wheel that holds the balls
    private final AimingHelper aiming = new AimingHelper(true); // math for how far the hive cell is
    // pedro drives the paths and reads the pinpoint. null = couldnt start
    private Follower follower;
    private String pedroError = null;

    //STEPS
    // WAIT = sit still 8 s, SPIN_UP = wait for flywheel speed, PUSH = shoot a ball,
    // OPEN = let the servo open, SPINDEX = turn the next ball up,
    // PATH_1 and PATH_2 = pedro drives the visualizer paths, DONE = nothing left
    private enum State { WAIT, SPIN_UP, PUSH, OPEN, SPINDEX, PATH_1, PATH_2, DONE }
    private State state = State.WAIT;

    //PATHS (from the pedro visualizer)
    private final Pose start = pose(Constants.WAIT_PATH_START);
    private final Pose point1 = pose(Constants.WAIT_PATH_POINT_1);
    private final Pose point2 = pose(Constants.WAIT_PATH_POINT_2);
    // true = that path would drive into the hive, so we dont run it
    private final boolean path1HitsHive = DriveToSpot.hiveInTheWay(start, point1);
    private final boolean path2HitsHive = DriveToSpot.hiveInTheWay(point1, point2);

    //SETTINGS AND COUNTERS
    private int ballsShot = 0; // goes up by 1 after each push
    private double distance = 0; // inches to the hive cell
    private String note = ""; // why it stopped, shows on the screen
    private final ElapsedTime matchTimer = new ElapsedTime(); // time since START
    private final ElapsedTime stepTimer = new ElapsedTime(); // time since the current step started
    private final ElapsedTime loopTimer = new ElapsedTime(); // how long each loop takes

    // runs once when INIT is pressed
    @Override
    public void init() {
        // bulk reads so loops are faster
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter.init(hardwareMap);
        transfer.init(hardwareMap); // opens it
        spindexer.init(hardwareMap);

        // if pedro cant start (like no pinpoint in the config), show why instead of crashing
        try {
            follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
            follower.setPose(start);
        } catch (Exception e) {
            follower = null;
            pedroError = e.getMessage();
        }
    }

    // runs over and over after INIT until START is pressed
    @Override
    public void init_loop() {
        telemetry.addLine("RED, tile in front of the hive, back touching the wall, front facing the hive");
        telemetry.addLine("a ball lined up with the transfer");
        telemetry.addData("Pedro", follower == null ? "NOT SET UP, shoots but wont drive" : "ok");
        if (pedroError != null) telemetry.addData("Why", pedroError);
        // warnings if the visualizer path is bad
        if (path1HitsHive) telemetry.addLine("PATH 1 GOES THROUGH THE HIVE, it wont drive. fix the points");
        else if (path2HitsHive) telemetry.addLine("PATH 2 GOES THROUGH THE HIVE, it stops after path 1. fix the points");
        if (point1.x() > 72 || point2.x() > 72) telemetry.addLine("path goes onto the blue side (G402)");
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: " + Constants.TRANSFER_MOTOR_NAME);
        if (!spindexer.isConnected()) telemetry.addLine("MISSING: a spindexer servo");
        telemetry.update();
    }

    // runs once when START is pressed
    @Override
    public void start() {
        if (follower != null) follower.setPose(start);

        // the cell on our side (red audience cell starts up)
        aiming.setAlliance(true);
        if (aiming.isFarCellUp()) aiming.hiveTipped();

        // robot doesnt move while shooting so the distance never changes
        distance = aiming.getDistance(start);
        // WAIT_SHOOT_RPM every shot. set it to 0 to go back to the lut
        if (Constants.WAIT_SHOOT_RPM > 0) shooter.setRpm(Constants.WAIT_SHOOT_RPM);
        else shooter.aimAt(distance);
        // flywheel starts spinning now so its fast by the time the wait is over
        matchTimer.reset();
        next(State.WAIT);
    }

    // runs over and over until the auto ends
    @Override
    public void loop() {
        // pedro reads the pinpoint and drives the path if there is one
        if (follower != null) follower.update();
        Pose pose = follower != null ? follower.pose() : start;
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
                // hold the push so the ball makes it into the flywheel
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
                        startPath1();
                    } else {
                        spindexer.spin(Constants.WAIT_SHOOT_SPINDEX_POWER);
                        next(State.SPINDEX);
                    }
                }
                break;

            case SPINDEX:
                // spindexer runs by time, no sensor
                if (stepTimer.seconds() >= Constants.WAIT_SHOOT_SPINDEX_SEC) {
                    spindexer.spin(0);
                    next(State.SPIN_UP);
                }
                break;

            case PATH_1:
                // pedro is done or its taking too long
                if (!follower.isBusy() || stepTimer.seconds() > Constants.WAIT_PATH_TIMEOUT_SEC) {
                    if (follower.isBusy()) note = "path 1 took too long";
                    if (path2HitsHive) {
                        finish("path 2 goes through the hive, stopped after path 1");
                    } else {
                        // path 2 backs into the park spot (reverse tangent like the visualizer)
                        follower.follow(line(point1, point2).reverseTangent());
                        next(State.PATH_2);
                    }
                }
                break;

            case PATH_2:
                if (!follower.isBusy()) finish(note.isEmpty() ? "done" : note);
                else if (stepTimer.seconds() > Constants.WAIT_PATH_TIMEOUT_SEC) finish("path 2 took too long");
                break;

            case DONE:
                // pedro holds the last spot, nothing else to do
                break;
        }

        // teleop can start from where auto left off
        Auto_TC3.lastPose = pose;

        telemetry.addData("State", state);
        telemetry.addData("Balls shot", ballsShot);
        telemetry.addData("Parking", parkStatus());
        telemetry.addData("Note", note);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", shooter.getActualRpm(), shooter.getTargetRpm());
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    // done shooting, start path 1 (or dont if its not safe)
    private void startPath1() {
        // shooting is over so turn it all off
        shooter.stop();
        transfer.stop();
        spindexer.stop();
        if (follower == null) {
            finish("no pedro, not driving");
        } else if (path1HitsHive) {
            finish("path 1 goes through the hive, not driving");
        } else {
            // straight line, keeps facing the same way (linear heading like the visualizer)
            follower.follow(line(start, point1).linear(start, point1));
            next(State.PATH_1);
        }
    }

    // one line for the screen: which path its on, or if its parked
    private String parkStatus() {
        switch (state) {
            case PATH_1:
                return "1/2 path 1";
            case PATH_2:
                return "2/2 path 2";
            case DONE:
                if (note.startsWith("done")) return "PARKED";
                return "NOT PARKED, " + note;
            default:
                return "not yet, still shooting";
        }
    }

    // {x, y, heading deg} -> pose
    private static Pose pose(double[] p) {
        return new Pose(p[0], p[1], Math.toRadians(p[2]));
    }

    // go to the next step and restart its timer
    private void next(State s) {
        state = s;
        stepTimer.reset();
    }

    // stop shooting stuff and say why. pedro keeps holding its spot
    private void finish(String why) {
        note = why;
        state = State.DONE;
        transfer.stop();
        spindexer.stop();
        shooter.stop();
    }

    // runs when the auto ends or stop is pressed, makes sure nothing keeps moving
    @Override
    public void stop() {
        transfer.stop();
        spindexer.stop();
        shooter.stop();
    }
}
