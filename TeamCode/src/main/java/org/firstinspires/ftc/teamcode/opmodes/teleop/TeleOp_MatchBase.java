package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.BallCounterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.RobotMemory;

public abstract class TeleOp_MatchBase extends OpMode {
    private final boolean isRed;

    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final BallCounterSubsystem balls = new BallCounterSubsystem();
    private final FlowerRampSubsystem ramp = new FlowerRampSubsystem();
    private final LauncherSubsystem launcher;

    private boolean knowsWhereItIs = false;
    private boolean lastIn, lastFull, lastClear, lastReset, lastRamp;
    private boolean lastFlywheel, lastSwap, lastUp, lastDown, lastLeft, lastRight, lastMovingHive;
    private boolean lastRobotStep;
    private long nextRobotStepNs = 0;
    private long lastLoopNs = 0;

    protected TeleOp_MatchBase(boolean isRed) {
        this.isRed = isRed;
        launcher = new LauncherSubsystem(isRed);
    }

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive.init(hardwareMap);
        localization.init(hardwareMap);
        intake.init(hardwareMap);
        balls.init(hardwareMap);
        ramp.init(hardwareMap);
        launcher.init(hardwareMap);

        balls.setCount(RobotMemory.lastBalls);
        if (RobotMemory.lastPose != null) {
            knowsWhereItIs = true;
            telemetry.addData("Position from the last opmode", "x %.0f  y %.0f",
                    RobotMemory.lastPose.x(), RobotMemory.lastPose.y());
            telemetry.addLine("wrong? press create in your reset corner after START");
        } else {
            telemetry.addLine("NO POSITION YET: press create in your reset corner after START");
        }
        telemetry.addLine(isRed ? "RED" : "BLUE");
        telemetry.update();
    }

    @Override
    public void start() {
        if (RobotMemory.lastPose != null) localization.setPose(RobotMemory.lastPose);
        launcher.closeGates();
    }

    @Override
    public void loop() {
        localization.update();

        if (gamepad1.back && !lastReset && localization.isConnected()) {
            localization.setPose(resetCorner());
            knowsWhereItIs = true;
            gamepad1.rumble(200);
        }
        lastReset = gamepad1.back;

        Pose pose = null;
        if (localization.isConnected() && knowsWhereItIs) {
            pose = localization.pose();
            if (Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) pose = null;
        }
        if (pose != null) pose = moveRobotSpot(pose);
        if (pose != null) RobotMemory.lastPose = pose;

        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);
        boolean still = forward == 0 && strafe == 0 && rotate == 0;

        if (gamepad1.a && !lastRamp) ramp.toggle();
        lastRamp = gamepad1.a;
        ramp.update();

        double indexerPower = runIntake();

        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
        boolean shooting = gamepad2.right_trigger > 0.5 || gamepad2.left_bumper;
        if (intake.getPower() > 0 && forward == 0 && !shooting) forward = Constants.INTAKE_DRIVE_POWER / speed;
        drive.drive(forward, strafe, rotate, speed);

        runShooters(pose, still, indexerPower);
        RobotMemory.lastBalls = balls.getCount();

        showTelemetry(pose, still);
    }

    private Pose moveRobotSpot(Pose pose) {
        double x = 0, y = 0;
        if (gamepad1.left_bumper) {
            if (gamepad1.dpad_right) x += Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_left) x -= Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_up) y += Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_down) y -= Constants.ROBOT_STEP_IN;
        }
        boolean step = x != 0 || y != 0;
        boolean first = step && !lastRobotStep;
        lastRobotStep = step;

        long now = System.nanoTime();
        if (!step || (!first && now - nextRobotStepNs < 0)) return pose;
        double wait = first ? Constants.ROBOT_STEP_WAIT_SEC : Constants.ROBOT_STEP_REPEAT_SEC;
        nextRobotStepNs = now + (long) (wait * 1e9);

        Pose moved = new Pose(pose.x() + x, pose.y() + y, pose.heading());
        localization.setPose(moved);
        return moved;
    }

    private double runIntake() {
        balls.update(intake.getPower());

        if (gamepad1.y && !lastClear) balls.setCount(0);
        lastClear = gamepad1.y;

        boolean in = gamepad1.right_trigger > 0.5;
        boolean out = gamepad1.left_trigger > 0.5;
        boolean full = balls.isFull();
        boolean canIntake = balls.canIntake(in);
        double indexerPower = 0;

        if (out) {
            intake.setPower(-Constants.INTAKE_POWER);
            indexerPower = -Constants.INDEXER_INTAKE_POWER;
        } else if (canIntake) {
            intake.setPower(Constants.INTAKE_POWER);
            indexerPower = Constants.INDEXER_INTAKE_POWER;
        } else {
            intake.stop();
        }

        if (full && (!lastFull || (in && !lastIn))) {
            gamepad1.rumble(1.0, 1.0, Constants.FULL_RUMBLE_MS);
        }
        lastFull = full;
        lastIn = in;

        return indexerPower;
    }

    private void runShooters(Pose pose, boolean still, double indexerPower) {
        boolean movingHive = gamepad2.back;
        if (movingHive) moveHive();
        if (!movingHive && lastMovingHive && launcher.saveHives()) gamepad2.rumble(200);
        lastMovingHive = movingHive;

        if (!movingHive && gamepad2.y && !lastFlywheel) launcher.toggleFlywheels();
        if (gamepad2.x && !lastSwap) launcher.swapHive();
        if (!movingHive && gamepad2.dpad_up && !lastUp) launcher.trim(Constants.RPM_TRIM_STEP);
        if (!movingHive && gamepad2.dpad_down && !lastDown) launcher.trim(-Constants.RPM_TRIM_STEP);
        if (!movingHive && gamepad2.dpad_left && !lastLeft) launcher.nudge(Constants.TURRET_NUDGE_DEG);
        if (!movingHive && gamepad2.dpad_right && !lastRight) launcher.nudge(-Constants.TURRET_NUDGE_DEG);

        lastFlywheel = gamepad2.y;
        lastSwap = gamepad2.x;
        lastUp = gamepad2.dpad_up;
        lastDown = gamepad2.dpad_down;
        lastLeft = gamepad2.dpad_left;
        lastRight = gamepad2.dpad_right;

        launcher.aim(pose);
        launcher.fire(gamepad2.right_trigger > 0.5 && still, gamepad2.left_bumper, indexerPower);

        if (launcher.getFiredSec() >= Constants.FIRE_CLEAR_SEC) balls.setCount(0);
    }

    private void moveHive() {
        double step = Constants.HIVE_STEP_IN;
        if (gamepad2.dpad_up && !lastUp) launcher.moveHive(0, step);
        if (gamepad2.dpad_down && !lastDown) launcher.moveHive(0, -step);
        if (gamepad2.dpad_right && !lastRight) launcher.moveHive(step, 0);
        if (gamepad2.dpad_left && !lastLeft) launcher.moveHive(-step, 0);
        if (gamepad2.y && !lastFlywheel) launcher.resetHive();
    }

    private Pose resetCorner() {
        double fromBack = Constants.ROBOT_LENGTH_IN / 2;
        double fromSide = Constants.ROBOT_WIDTH_IN / 2;
        return isRed ? new Pose(fromBack, Constants.FIELD_SIZE_IN - fromSide, 0)
                : new Pose(Constants.FIELD_SIZE_IN - fromBack, fromSide, Math.PI);
    }

    private void showTelemetry(Pose pose, boolean still) {
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        if (!localization.isConnected()) {
            telemetry.addLine("NO PINPOINT: turrets go straight, aim with the robot");
        } else if (pose == null) {
            telemetry.addLine("NO POSITION: press create in your reset corner");
        } else {
            telemetry.addData(gamepad1.left_bumper ? "SETTING ROBOT" : "Robot", "x %.1f  y %.1f  heading %.0f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }

        telemetry.addData(isRed ? "RED balls" : "BLUE balls", "%d / %d%s", balls.getCount(), Constants.MAX_BALLS,
                balls.isFull() ? "  FULL, let go and hold R2 again to keep going" : "");
        telemetry.addData("Pollen", launcher.pollenStatus());
        telemetry.addData("Nectar", launcher.nectarStatus());
        telemetry.addData("Hive", launcher.hiveStatus());
        telemetry.addData(lastMovingHive ? "MOVING HIVE SPOT" : "Hive spot", launcher.hiveCoords());
        telemetry.addData("Trim", launcher.trimStatus());
        telemetry.addData("Flower ramp", ramp.status());

        if (gamepad2.right_trigger > 0.5 && !still) telemetry.addLine("STOP DRIVING TO SHOOT (or hold L1)");

        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR");
        if (!intake.isConnected()) telemetry.addLine("NO MOTOR " + Constants.INTAKE_MOTOR_NAME);
        if (!launcher.isIndexerConnected()) telemetry.addLine("NO MOTOR " + Constants.INDEXER_MOTOR_NAME);
        if (!balls.isConnected()) telemetry.addLine("NO BALL SENSOR, count the balls yourself");
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        ramp.off();
        launcher.saveHives();
        launcher.stop();
    }
}
