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

public abstract class Auto_MatchBase extends OpMode {
    private enum State { WAIT, SHOOT, DRIVE_OUT, DRIVE_PARK, BLIND, DONE }

    private final double[][] path;
    private final double headingDeg;
    private final Pose startPose;

    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final LauncherSubsystem launcher;
    private final DriveToPoint driver = new DriveToPoint();

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();

    private State state = State.WAIT;
    private boolean shoot;
    private int waitSec;
    private boolean shotBalls = false;
    private Pose lastGoodPose;
    private int badLoops = 0;
    private String note = "";
    private boolean lastX, lastUp, lastDown;

    protected Auto_MatchBase(boolean isRed, double[][] path, double headingDeg, boolean hiveStartsUp) {
        this.path = path;
        this.headingDeg = headingDeg;
        startPose = new Pose(path[0][0], path[0][1], Math.toRadians(headingDeg));
        lastGoodPose = startPose;
        launcher = new LauncherSubsystem(isRed);
        shoot = hiveStartsUp;
        waitSec = hiveStartsUp ? 0 : Constants.AUTO_TIP_WAIT_SEC;
    }

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive.init(hardwareMap);
        localization.init(hardwareMap);
        launcher.init(hardwareMap);
        launcher.closeGates();
    }

    @Override
    public void init_loop() {
        localization.setPose(startPose);

        if (gamepad1.x && !lastX) shoot = !shoot;
        if (gamepad1.dpad_up && !lastUp) waitSec = Math.min(15, waitSec + 1);
        if (gamepad1.dpad_down && !lastDown) waitSec = Math.max(0, waitSec - 1);
        lastX = gamepad1.x;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        telemetry.addLine(getClass().getSimpleName());
        telemetry.addLine(shoot ? "PLAN: wait " + waitSec + " s, shoot, park" : "PLAN: JUST PARK");
        telemetry.addLine("square = shoot / just park    dpad up/down = wait");
        telemetry.addLine("back touching the wall, intake facing the hive");
        if (!localization.isConnected()) telemetry.addLine("NO PINPOINT: cant park, only moves off the wall");
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR");
        telemetry.update();
    }

    @Override
    public void start() {
        localization.setPose(startPose);
        launcher.setFlywheels(shoot);
        matchTimer.reset();
        go(State.WAIT);
        if (!shoot) startDriving();
    }

    @Override
    public void loop() {
        localization.update();
        Pose pose = localization.isConnected() ? localization.pose() : startPose;
        if (Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            pose = lastGoodPose;
            badLoops++;
            if (badLoops > 5 && (state == State.DRIVE_OUT || state == State.DRIVE_PARK)) finish("PINPOINT STOPPED WORKING");
        } else {
            lastGoodPose = pose;
            badLoops = 0;
        }

        if (state == State.WAIT || state == State.SHOOT) launcher.aim(pose);

        switch (state) {
            case WAIT:
                if (stateTimer.seconds() >= waitSec) go(State.SHOOT);
                break;

            case SHOOT:
                launcher.fire(true, false, 0);
                shotBalls = shotBalls || launcher.getFiredSec() >= Constants.FIRE_CLEAR_SEC;
                if (launcher.getFiredSec() >= Constants.AUTO_FIRE_SEC
                        || stateTimer.seconds() > Constants.AUTO_SHOOT_MAX_SEC
                        || matchTimer.seconds() > Constants.AUTO_PARK_BY_SEC) {
                    launcher.fire(false, false, 0);
                    launcher.setFlywheels(false);
                    launcher.aim(pose);
                    startDriving();
                }
                break;

            case DRIVE_OUT:
                if (driver.failed(pose)) {
                    finish("COULDNT REACH THE FIRST POINT");
                } else if (driver.drive(drive, pose)) {
                    driver.start(pose, path[2], headingDeg);
                    go(State.DRIVE_PARK);
                }
                break;

            case DRIVE_PARK:
                if (driver.failed(pose)) {
                    finish("COULDNT REACH PARK");
                } else if (driver.drive(drive, pose)) {
                    finish("parked");
                }
                break;

            case BLIND:
                drive.drive(Constants.AUTO_BLIND_POWER, 0, 0, 1.0);
                if (stateTimer.seconds() > Constants.AUTO_BLIND_SEC) finish("no pinpoint, moved off the wall");
                break;

            case DONE:
                drive.stop();
                break;
        }

        RobotMemory.lastPose = localization.isConnected() ? pose : null;
        RobotMemory.lastBalls = shotBalls ? 0 : Constants.MAX_BALLS;

        telemetry.addData("State", "%s  %s", state, note);
        telemetry.addData("Time", "%.1f", matchTimer.seconds());
        telemetry.addData("Pollen", launcher.pollenStatus());
        telemetry.addData("Robot", "x %.1f  y %.1f  heading %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    private void startDriving() {
        if (!localization.isConnected()) {
            go(State.BLIND);
            return;
        }
        driver.start(lastGoodPose, path[1], headingDeg);
        go(State.DRIVE_OUT);
    }

    private void finish(String why) {
        note = why;
        drive.stop();
        go(State.DONE);
    }

    private void go(State next) {
        state = next;
        stateTimer.reset();
    }

    @Override
    public void stop() {
        drive.stop();
        launcher.stop();
    }
}
