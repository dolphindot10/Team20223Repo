package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.DriveToPoint;
import org.firstinspires.ftc.teamcode.utils.RobotMemory;

// the auto. wait, shoot, drive to one spot, then park
// the 4 autos run this and only tell it the color, the path and which way to face
public abstract class Auto_MatchBase extends OpMode {
    // the steps. it is always in exactly one of these
    private enum State { WAIT, SHOOT, DRIVE_OUT, DRIVE_PARK, BLIND, DONE }

    // 3 spots: start, drive here first, park
    private final double[][] path;
    // which way it faces the whole time
    private final double headingDeg;
    // where it starts
    private final Pose startPose;

    // the parts of the robot this uses
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final LauncherSubsystem launcher;
    private final DriveToPoint driver = new DriveToPoint();

    // two stopwatches. one for all of auto, one for the step we are in
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();

    // the step we are in now
    private State state = State.WAIT;
    // true = shoot then park, false = just park
    private boolean shoot;
    // seconds to wait before shooting
    private int waitSec;
    // did we really shoot
    private boolean shotBalls = false;
    // the last position that made sense
    private Pose lastGoodPose;
    // how many bad readings in a row
    private int badLoops = 0;
    // why it stopped, for the screen
    private String note = "";
    // buttons from the last loop
    private boolean lastX, lastUp, lastDown;

    // saves what the 4 autos give it
    protected Auto_MatchBase(boolean isRed, double[][] path, double headingDeg, boolean hiveStartsUp) {
        this.path = path;
        this.headingDeg = headingDeg;
        startPose = new Pose(path[0][0], path[0][1], Math.toRadians(headingDeg));
        lastGoodPose = startPose;
        launcher = new LauncherSubsystem(isRed);
        shoot = hiveStartsUp;
        // our hive starts up = shoot now. starts down = wait for our partner to tip it
        waitSec = hiveStartsUp ? 0 : Constants.AUTO_TIP_WAIT_SEC;
    }

    // runs once on INIT
    @Override
    public void init() {
        // faster sensor reading
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find the hardware
        drive.init(hardwareMap);
        localization.init(hardwareMap);
        launcher.init(hardwareMap);
        launcher.closeGates();
    }

    // runs over and over between INIT and START
    @Override
    public void init_loop() {
        // keep telling it we are at the start spot
        localization.setPose(startPose);

        // square changes the plan, dpad changes the wait
        if (gamepad1.x && !lastX) shoot = !shoot;
        if (gamepad1.dpad_up && !lastUp) waitSec = Math.min(15, waitSec + 1);
        if (gamepad1.dpad_down && !lastDown) waitSec = Math.max(0, waitSec - 1);
        lastX = gamepad1.x;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // show the plan
        telemetry.addLine(getClass().getSimpleName());
        telemetry.addLine(shoot ? "PLAN: wait " + waitSec + " s, shoot, park" : "PLAN: JUST PARK");
        telemetry.addLine("square = shoot / just park    dpad up/down = wait");
        telemetry.addLine("back touching the wall, intake facing the hive");
        if (!localization.isConnected()) telemetry.addLine("NO PINPOINT: cant park, only moves off the wall");
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR");
        telemetry.update();
    }

    // runs once on START
    @Override
    public void start() {
        localization.setPose(startPose);
        // start spinning if we plan to shoot
        launcher.setFlywheels(shoot);
        matchTimer.reset();
        go(State.WAIT);
        // just parking, so go right away
        if (!shoot) startDriving();
    }

    // runs over and over after START
    @Override
    public void loop() {
        // where are we
        localization.update();
        Pose pose = localization.isConnected() ? localization.pose() : startPose;
        // bad reading. use the last good one, and stop if it keeps happening
        if (Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            pose = lastGoodPose;
            badLoops++;
            if (badLoops > 5 && (state == State.DRIVE_OUT || state == State.DRIVE_PARK)) finish("PINPOINT STOPPED WORKING");
        } else {
            // good reading, remember it
            lastGoodPose = pose;
            badLoops = 0;
        }

        // aim while waiting and shooting
        if (state == State.WAIT || state == State.SHOOT) launcher.aim(pose);

        // do only the step we are in
        switch (state) {
            // wait, then shoot
            case WAIT:
                if (stateTimer.seconds() >= waitSec) go(State.SHOOT);
                break;

            // hold fire, just like a driver holding R2
            case SHOOT:
                launcher.fire(true, false, 0);
                shotBalls = shotBalls || launcher.getFiredSec() >= Constants.FIRE_CLEAR_SEC;
                // shot enough, or tried too long, or its time to park
                if (launcher.getFiredSec() >= Constants.AUTO_FIRE_SEC
                        || stateTimer.seconds() > Constants.AUTO_SHOOT_MAX_SEC
                        || matchTimer.seconds() > Constants.AUTO_PARK_BY_SEC) {
                    // stop shooting and start driving
                    launcher.fire(false, false, 0);
                    launcher.setFlywheels(false);
                    launcher.aim(pose);
                    startDriving();
                }
                break;

            // drive to the first spot, so we dont hit the hive
            case DRIVE_OUT:
                if (driver.failed(pose)) {
                    finish("COULDNT REACH THE FIRST POINT");
                } else if (driver.drive(drive, pose)) {
                    driver.start(pose, path[2], headingDeg);
                    go(State.DRIVE_PARK);
                }
                break;

            // drive to the park spot
            case DRIVE_PARK:
                if (driver.failed(pose)) {
                    finish("COULDNT REACH PARK");
                } else if (driver.drive(drive, pose)) {
                    finish("parked");
                }
                break;

            // no pinpoint. just go forward a little to get off the wall
            case BLIND:
                drive.drive(Constants.AUTO_BLIND_POWER, 0, 0, 1.0);
                if (stateTimer.seconds() > Constants.AUTO_BLIND_SEC) finish("no pinpoint, moved off the wall");
                break;

            // finished, stay still
            case DONE:
                drive.stop();
                break;
        }

        // teleop starts with these
        RobotMemory.lastPose = localization.isConnected() ? pose : null;
        RobotMemory.lastBalls = shotBalls ? 0 : Constants.MAX_BALLS;

        // words on the screen
        telemetry.addData("State", "%s  %s", state, note);
        telemetry.addData("Time", "%.1f", matchTimer.seconds());
        telemetry.addData("Pollen", launcher.pollenStatus());
        telemetry.addData("Robot", "x %.1f  y %.1f  heading %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    // starts the first drive
    private void startDriving() {
        // cant drive to a spot if we dont know where we are
        if (!localization.isConnected()) {
            go(State.BLIND);
            return;
        }
        driver.start(lastGoodPose, path[1], headingDeg);
        go(State.DRIVE_OUT);
    }

    // stop and say why
    private void finish(String why) {
        note = why;
        drive.stop();
        go(State.DONE);
    }

    // change the step and restart its stopwatch
    private void go(State next) {
        state = next;
        stateTimer.reset();
    }

    // runs once on STOP
    @Override
    public void stop() {
        drive.stop();
        launcher.stop();
    }
}
