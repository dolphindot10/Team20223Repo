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

// THE MATCH TELEOP. everything the drivers do is in here
// abstract = you cant run it by itself. TeleOp_Red and TeleOp_Blue run it and tell it the color
public abstract class TeleOp_MatchBase extends OpMode {
    // true = red
    private final boolean isRed;

    // all the parts of the robot
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final BallCounterSubsystem balls = new BallCounterSubsystem();
    private final FlowerRampSubsystem ramp = new FlowerRampSubsystem();
    private final LauncherSubsystem launcher;

    // false until the corner reset or an auto tells it
    private boolean knowsWhereItIs = false;
    // what each button was last loop, so one press counts once. player 1
    private boolean lastIn, lastFull, lastClear, lastReset, lastRamp;
    // same for player 2
    private boolean lastFlywheel, lastSwap, lastUp, lastDown, lastLeft, lastRight, lastMovingHive;
    // for moving the robot x y with L1 + dpad
    private boolean lastRobotStep;
    private long nextRobotStepNs = 0;
    // for the loop time
    private long lastLoopNs = 0;

    // TeleOp_Red gives true, TeleOp_Blue gives false
    protected TeleOp_MatchBase(boolean isRed) {
        this.isRed = isRed;
        launcher = new LauncherSubsystem(isRed);
    }

    // runs once on INIT
    @Override
    public void init() {
        // faster sensor reading
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // find all the hardware
        drive.init(hardwareMap);
        localization.init(hardwareMap);
        intake.init(hardwareMap);
        balls.init(hardwareMap);
        ramp.init(hardwareMap);
        launcher.init(hardwareMap);

        // keep the count from auto
        balls.setCount(RobotMemory.lastBalls);
        // auto told us where we are
        if (RobotMemory.lastPose != null) {
            knowsWhereItIs = true;
            telemetry.addData("Position from the last opmode", "x %.0f  y %.0f",
                    RobotMemory.lastPose.x(), RobotMemory.lastPose.y());
            telemetry.addLine("wrong? press create in your reset corner after START");
        } else {
            // no auto ran, so the driver has to do the corner reset
            telemetry.addLine("NO POSITION YET: press create in your reset corner after START");
        }
        telemetry.addLine(isRed ? "RED" : "BLUE");
        telemetry.update();
    }

    // runs once on START
    @Override
    public void start() {
        // start from where auto ended
        if (RobotMemory.lastPose != null) localization.setPose(RobotMemory.lastPose);
        // gates closed so no balls fall in
        launcher.closeGates();
    }

    // runs over and over after START. this is the main part
    @Override
    public void loop() {
        // read the pinpoint
        localization.update();

        // create = CORNER RESET. sets x and y to the corner and shakes the controller
        if (gamepad1.back && !lastReset && localization.isConnected()) {
            localization.setPose(resetCorner());
            knowsWhereItIs = true;
            gamepad1.rumble(200);
        }
        // remember the button for the next loop
        lastReset = gamepad1.back;

        // null = we dont know where we are
        Pose pose = null;
        // get the position
        if (localization.isConnected() && knowsWhereItIs) {
            pose = localization.pose();
            // NaN = the pinpoint sent junk, dont use it
            if (Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) pose = null;
        }
        // L1 + dpad can change it
        if (pose != null) pose = moveRobotSpot(pose);
        // remember it in case the program restarts
        if (pose != null) RobotMemory.lastPose = pose;

        // player 1 sticks. up is negative on a controller so flip it
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);
        // true if the driver isnt touching the sticks. we only shoot when still
        boolean still = forward == 0 && strafe == 0 && rotate == 0;

        // cross = flower ramp up or down
        if (gamepad1.a && !lastRamp) ramp.toggle();
        lastRamp = gamepad1.a;
        // moves the ramp a little every loop
        ramp.update();

        // run the intake. it gives back what the indexer should do
        double indexerPower = runIntake();

        // R1 = slow
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
        // is player 2 holding R2 or L1
        boolean shooting = gamepad2.right_trigger > 0.5 || gamepad2.left_bumper;
        // intaking and the stick isnt pushed = roll forward slowly to grab balls
        // not while shooting. / speed cancels the slow button so it still rolls
        if (intake.getPower() > 0 && forward == 0 && !shooting) forward = Constants.INTAKE_DRIVE_POWER / speed;
        // move the robot
        drive.drive(forward, strafe, rotate, speed);

        // player 2 stuff and shooting
        runShooters(pose, still, indexerPower);
        // remember the count
        RobotMemory.lastBalls = balls.getCount();

        // words on the screen
        showTelemetry(pose, still);
    }

    // hold L1 + dpad to fix the robots x y. doesnt move the wheels
    private Pose moveRobotSpot(Pose pose) {
        // how much to change x and y
        double x = 0, y = 0;
        // right = toward blue, up = toward the far wall
        if (gamepad1.left_bumper) {
            if (gamepad1.dpad_right) x += Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_left) x -= Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_up) y += Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_down) y -= Constants.ROBOT_STEP_IN;
        }
        // is a dpad button pressed
        boolean step = x != 0 || y != 0;
        // is it a new press
        boolean first = step && !lastRobotStep;
        lastRobotStep = step;

        long now = System.nanoTime();
        // nothing pressed, or not time for the next step yet
        if (!step || (!first && now - nextRobotStepNs < 0)) return pose;
        // wait longer after the first tap, then go fast while its held
        double wait = first ? Constants.ROBOT_STEP_WAIT_SEC : Constants.ROBOT_STEP_REPEAT_SEC;
        nextRobotStepNs = now + (long) (wait * 1e9);

        // same heading, new x y
        Pose moved = new Pose(pose.x() + x, pose.y() + y, pose.heading());
        // tell the pinpoint
        localization.setPose(moved);
        return moved;
    }

    // THE INTAKE PART
    private double runIntake() {
        // check the ball sensor
        balls.update(intake.getPower());

        // triangle = count back to 0
        if (gamepad1.y && !lastClear) balls.setCount(0);
        lastClear = gamepad1.y;

        // R2 = in, L2 = out. past half = pressed
        boolean in = gamepad1.right_trigger > 0.5;
        boolean out = gamepad1.left_trigger > 0.5;
        // do we have 4
        boolean full = balls.isFull();
        // stops at 4. let go and hold R2 again to keep going
        boolean canIntake = balls.canIntake(in);
        // 0 unless something below changes it
        double indexerPower = 0;

        // spit out. minus = backwards
        if (out) {
            intake.setPower(-Constants.INTAKE_POWER);
            indexerPower = -Constants.INDEXER_INTAKE_POWER;
        } else if (canIntake) {
            // pull in, and the indexer moves balls up
            intake.setPower(Constants.INTAKE_POWER);
            indexerPower = Constants.INDEXER_INTAKE_POWER;
        } else {
            // not pressed, or full
            intake.stop();
        }

        // shake the controller when it hits 4, and every time they press R2 while its full
        if (full && (!lastFull || (in && !lastIn))) {
            gamepad1.rumble(1.0, 1.0, Constants.FULL_RUMBLE_MS);
        }
        // remember for the next loop
        lastFull = full;
        lastIn = in;

        // give it back to loop
        return indexerPower;
    }

    // THE PLAYER 2 PART
    private void runShooters(Pose pose, boolean still, double indexerPower) {
        // holding create = the dpad moves the hive spot
        boolean movingHive = gamepad2.back;
        if (movingHive) moveHive();
        // just let go of create, so save it
        if (!movingHive && lastMovingHive && launcher.saveHives()) gamepad2.rumble(200);
        lastMovingHive = movingHive;

        // triangle = flywheels on / off
        if (!movingHive && gamepad2.y && !lastFlywheel) launcher.toggleFlywheels();
        // square = other hive
        if (gamepad2.x && !lastSwap) launcher.swapHive();
        // dpad up / down = rpm, left / right = turrets
        if (!movingHive && gamepad2.dpad_up && !lastUp) launcher.trim(Constants.RPM_TRIM_STEP);
        if (!movingHive && gamepad2.dpad_down && !lastDown) launcher.trim(-Constants.RPM_TRIM_STEP);
        if (!movingHive && gamepad2.dpad_left && !lastLeft) launcher.nudge(Constants.TURRET_NUDGE_DEG);
        if (!movingHive && gamepad2.dpad_right && !lastRight) launcher.nudge(-Constants.TURRET_NUDGE_DEG);

        // remember the buttons for the next loop
        lastFlywheel = gamepad2.y;
        lastSwap = gamepad2.x;
        lastUp = gamepad2.dpad_up;
        lastDown = gamepad2.dpad_down;
        lastLeft = gamepad2.dpad_left;
        lastRight = gamepad2.dpad_right;

        // point both turrets at the hive
        launcher.aim(pose);
        // R2 only works when still. L1 works all the time
        launcher.fire(gamepad2.right_trigger > 0.5 && still, gamepad2.left_bumper, indexerPower);

        // we shot for 2 seconds, so the robot is empty. count back to 0
        if (launcher.getFiredSec() >= Constants.FIRE_CLEAR_SEC) balls.setCount(0);
    }

    // create + dpad, and create + triangle to put it back
    private void moveHive() {
        double step = Constants.HIVE_STEP_IN;
        if (gamepad2.dpad_up && !lastUp) launcher.moveHive(0, step);
        if (gamepad2.dpad_down && !lastDown) launcher.moveHive(0, -step);
        if (gamepad2.dpad_right && !lastRight) launcher.moveHive(step, 0);
        if (gamepad2.dpad_left && !lastLeft) launcher.moveHive(-step, 0);
        if (gamepad2.y && !lastFlywheel) launcher.resetHive();
    }

    // where the robot is during the corner reset. back on our wall, side on the other wall
    private Pose resetCorner() {
        // the middle of the robot is half a robot away from each wall
        double fromBack = Constants.ROBOT_LENGTH_IN / 2;
        double fromSide = Constants.ROBOT_WIDTH_IN / 2;
        // red and blue use opposite corners. red faces 0 degrees, blue faces 180
        return isRed ? new Pose(fromBack, Constants.FIELD_SIZE_IN - fromSide, 0)
                : new Pose(Constants.FIELD_SIZE_IN - fromBack, fromSide, Math.PI);
    }

    // only words on the screen from here
    private void showTelemetry(Pose pose, boolean still) {
        // loop time
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // robot position goes first
        if (!localization.isConnected()) {
            telemetry.addLine("NO PINPOINT: turrets go straight, aim with the robot");
        } else if (pose == null) {
            telemetry.addLine("NO POSITION: press create in your reset corner");
        } else {
            telemetry.addData(gamepad1.left_bumper ? "SETTING ROBOT" : "Robot", "x %.1f  y %.1f  heading %.0f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }

        // balls
        telemetry.addData(isRed ? "RED balls" : "BLUE balls", "%d / %d%s", balls.getCount(), Constants.MAX_BALLS,
                balls.isFull() ? "  FULL, let go and hold R2 again to keep going" : "");
        // what each shooter is doing
        telemetry.addData("Pollen", launcher.pollenStatus());
        telemetry.addData("Nectar", launcher.nectarStatus());
        telemetry.addData("Hive", launcher.hiveStatus());
        telemetry.addData(lastMovingHive ? "MOVING HIVE SPOT" : "Hive spot", launcher.hiveCoords());
        telemetry.addData("Trim", launcher.trimStatus());
        telemetry.addData("Flower ramp", ramp.status());

        // tell them why it isnt shooting
        if (gamepad2.right_trigger > 0.5 && !still) telemetry.addLine("STOP DRIVING TO SHOOT (or hold L1)");

        // only shows if something is missing
        if (!drive.isConnected()) telemetry.addLine("MISSING A DRIVE MOTOR");
        if (!intake.isConnected()) telemetry.addLine("NO MOTOR " + Constants.INTAKE_MOTOR_NAME);
        if (!launcher.isIndexerConnected()) telemetry.addLine("NO MOTOR " + Constants.INDEXER_MOTOR_NAME);
        if (!balls.isConnected()) telemetry.addLine("NO BALL SENSOR, count the balls yourself");
        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.update();
    }

    // tiny stick numbers count as 0
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // runs once on STOP, everything off
    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        ramp.off();
        launcher.saveHives();
        launcher.stop();
    }
}
