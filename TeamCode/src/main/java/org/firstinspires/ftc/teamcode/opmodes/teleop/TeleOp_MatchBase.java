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
    // red and blue do all the same stuff, only the hive and the corner are different
    private final boolean isRed;

    // all the parts of the robot
    // new = make one. each of these is its own file you already read
    private final MecanumDriveSubsystemRobot drive = new MecanumDriveSubsystemRobot();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final BallCounterSubsystem balls = new BallCounterSubsystem();
    private final FlowerRampSubsystem ramp = new FlowerRampSubsystem();
    // no = new here, because it needs the color first. its made below
    private final LauncherSubsystem launcher;

    // false until the corner reset or an auto tells it
    private boolean knowsWhereItIs = false;
    // what each button was last loop, so one press counts once. player 1
    // the loop runs so fast that one press lasts many loops. thats why we need these
    private boolean lastIn, lastFull, lastClear, lastReset, lastRamp;
    // same for player 2
    private boolean lastFlywheel, lastSwap, lastUp, lastDown, lastLeft, lastRight, lastMovingHive;
    // for moving the robot x y with L1 + dpad
    private boolean lastRobotStep;
    private long nextRobotStepNs = 0;
    // for the loop time
    private long lastLoopNs = 0;

    // TeleOp_Red gives true, TeleOp_Blue gives false
    // constructor, runs first. saves the color and makes the launcher with it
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
        // if something isnt found it doesnt crash, the screen says whats missing
        drive.init(hardwareMap);
        localization.init(hardwareMap);
        intake.init(hardwareMap);
        balls.init(hardwareMap);
        ramp.init(hardwareMap);
        launcher.init(hardwareMap);

        // keep the count from auto
        // auto starts with 4, so its 4 if auto didnt shoot, 0 if it did
        balls.setCount(RobotMemory.lastBalls);
        // auto told us where we are
        // pose = x, y and heading. null = no auto ran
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
        // has to be first, everything else uses the position
        localization.update();

        // create = CORNER RESET. sets x and y to the corner and shakes the controller
        // create is called back in the code. && !lastReset = only the moment you press it
        if (gamepad1.back && !lastReset && localization.isConnected()) {
            localization.setPose(resetCorner());
            knowsWhereItIs = true;
            // shake for 200 milliseconds so the driver knows it worked
            gamepad1.rumble(200);
        }
        // remember the button for the next loop
        lastReset = gamepad1.back;

        // null = we dont know where we are
        Pose pose = null;
        // get the position
        // needs both: a pinpoint, and someone told it where we started
        if (localization.isConnected() && knowsWhereItIs) {
            pose = localization.pose();
            // NaN = the pinpoint sent junk, dont use it
            // isNaN = is it not a real number. || = or
            if (Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) pose = null;
        }
        // L1 + dpad can change it
        if (pose != null) pose = moveRobotSpot(pose);
        // remember it in case the program restarts
        if (pose != null) RobotMemory.lastPose = pose;

        // player 1 sticks. up is negative on a controller so flip it
        // deadband = ignore tiny stick wiggles. its explained at the bottom
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);
        // true if the driver isnt touching the sticks. we only shoot when still
        // == asks if its 0. deadband makes it exactly 0, thats why this works
        boolean still = forward == 0 && strafe == 0 && rotate == 0;

        // cross = flower ramp up or down
        // a = cross. toggle = down if its up, up if its down
        if (gamepad1.a && !lastRamp) ramp.toggle();
        lastRamp = gamepad1.a;
        // moves the ramp a little every loop
        ramp.update();

        // run the intake. it gives back what the indexer should do
        double indexerPower = runIntake();

        // R1 = slow
        // held = 0.35, not held = 1.0 (full speed)
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
        // is player 2 holding R2 or L1
        // right_trigger is R2 and goes 0 to 1, so over 0.5 = pressed. left_bumper is L1
        boolean shooting = gamepad2.right_trigger > 0.5 || gamepad2.left_bumper;
        // intaking and the stick isnt pushed = roll forward slowly to grab balls
        // not while shooting. / speed cancels the slow button so it still rolls
        // example with slow: 0.2 / 0.35 = 0.57, and then x 0.35 is 0.2 again
        if (intake.getPower() > 0 && forward == 0 && !shooting) forward = Constants.INTAKE_DRIVE_POWER / speed;
        // move the robot
        drive.drive(forward, strafe, rotate, speed);

        // player 2 stuff and shooting
        // it needs to know where we are, if we are still, and the indexer power
        runShooters(pose, still, indexerPower);
        // remember the count
        RobotMemory.lastBalls = balls.getCount();

        // words on the screen
        showTelemetry(pose, still);
    }

    // hold L1 + dpad to fix the robots x y. doesnt move the wheels
    // for when the position is a little off and theres no time for a corner reset
    private Pose moveRobotSpot(Pose pose) {
        // how much to change x and y
        double x = 0, y = 0;
        // right = toward blue, up = toward the far wall
        // no L1 = x and y stay 0, so nothing changes
        if (gamepad1.left_bumper) {
            if (gamepad1.dpad_right) x += Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_left) x -= Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_up) y += Constants.ROBOT_STEP_IN;
            if (gamepad1.dpad_down) y -= Constants.ROBOT_STEP_IN;
        }
        // is a dpad button pressed
        // != 0 means it changed
        boolean step = x != 0 || y != 0;
        // is it a new press
        boolean first = step && !lastRobotStep;
        lastRobotStep = step;

        long now = System.nanoTime();
        // nothing pressed, or not time for the next step yet
        // ! = not. first press goes right away, after that it waits for the timer
        if (!step || (!first && now - nextRobotStepNs < 0)) return pose;
        // wait longer after the first tap, then go fast while its held
        // 0.4 sec after the first tap, then every 0.1 sec
        double wait = first ? Constants.ROBOT_STEP_WAIT_SEC : Constants.ROBOT_STEP_REPEAT_SEC;
        // now + wait = the time when the next step is allowed
        nextRobotStepNs = now + (long) (wait * 1e9);

        // same heading, new x y
        Pose moved = new Pose(pose.x() + x, pose.y() + y, pose.heading());
        // tell the pinpoint
        localization.setPose(moved);
        return moved;
    }

    // THE INTAKE PART
    // gives back the indexer power, because the shooters might need the indexer instead
    private double runIntake() {
        // check the ball sensor
        // it uses the power from the last loop to know if balls go in or out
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
        // the rule for this is in BallCounterSubsystem
        boolean canIntake = balls.canIntake(in);
        // 0 unless something below changes it
        double indexerPower = 0;

        // spit out. minus = backwards
        // out is checked first, so L2 always wins even if they hold both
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
        // 1.0, 1.0 = both shakers full power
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
    // everything player 2 does
    private void runShooters(Pose pose, boolean still, double indexerPower) {
        // holding create = the dpad moves the hive spot
        boolean movingHive = gamepad2.back;
        // so while create is held the dpad doesnt change rpm or turrets
        if (movingHive) moveHive();
        // just let go of create, so save it
        // was held last loop, not held now = they just let go
        if (!movingHive && lastMovingHive && launcher.saveHives()) gamepad2.rumble(200);
        lastMovingHive = movingHive;

        // triangle = flywheels on / off
        // y = triangle. press it before you try to shoot
        if (!movingHive && gamepad2.y && !lastFlywheel) launcher.toggleFlywheels();
        // square = other hive
        // x = square
        if (gamepad2.x && !lastSwap) launcher.swapHive();
        // dpad up / down = rpm, left / right = turrets
        // 50 rpm each press
        if (!movingHive && gamepad2.dpad_up && !lastUp) launcher.trim(Constants.RPM_TRIM_STEP);
        if (!movingHive && gamepad2.dpad_down && !lastDown) launcher.trim(-Constants.RPM_TRIM_STEP);
        // 2 degrees each press. left is plus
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
        // runs every loop, even when nobody is shooting, so its already aimed
        launcher.aim(pose);
        // R2 only works when still. L1 works all the time
        // 3 things: is R2 held and we are still, is L1 held, and the intakes indexer power
        launcher.fire(gamepad2.right_trigger > 0.5 && still, gamepad2.left_bumper, indexerPower);

        // we shot for 2 seconds, so the robot is empty. count back to 0
        if (launcher.getFiredSec() >= Constants.FIRE_CLEAR_SEC) balls.setCount(0);
    }

    // create + dpad, and create + triangle to put it back
    // first number is x, second is y
    private void moveHive() {
        double step = Constants.HIVE_STEP_IN;
        if (gamepad2.dpad_up && !lastUp) launcher.moveHive(0, step);
        if (gamepad2.dpad_down && !lastDown) launcher.moveHive(0, -step);
        if (gamepad2.dpad_right && !lastRight) launcher.moveHive(step, 0);
        if (gamepad2.dpad_left && !lastLeft) launcher.moveHive(-step, 0);
        if (gamepad2.y && !lastFlywheel) launcher.resetHive();
    }

    // where the robot is during the corner reset. back on our wall, side on the other wall
    // it has to touch both walls, or every shot will be off
    private Pose resetCorner() {
        // the middle of the robot is half a robot away from each wall
        double fromBack = Constants.ROBOT_LENGTH_IN / 2;
        double fromSide = Constants.ROBOT_WIDTH_IN / 2;
        // red and blue use opposite corners. red faces 0 degrees, blue faces 180
        // red: x is small and y is big. blue: x is big and y is small. Math.PI = 180 degrees
        return isRed ? new Pose(fromBack, Constants.FIELD_SIZE_IN - fromSide, 0)
                : new Pose(Constants.FIELD_SIZE_IN - fromBack, fromSide, Math.PI);
    }

    // only words on the screen from here
    // nothing in here moves the robot
    private void showTelemetry(Pose pose, boolean still) {
        // loop time
        long now = System.nanoTime();
        // first loop has nothing to compare to, so its 0. lower is better
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // robot position goes first
        if (!localization.isConnected()) {
            telemetry.addLine("NO PINPOINT: turrets go straight, aim with the robot");
        } else if (pose == null) {
            telemetry.addLine("NO POSITION: press create in your reset corner");
        } else {
            // toDegrees because the code uses radians, and degrees are easier to read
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
        // sends it all to the driver station
        telemetry.update();
    }

    // tiny stick numbers count as 0
    // DEADBAND = a small zone around the middle of the stick that we ignore
    // a stick you arent touching can still say 0.02. without this the robot could creep
    // and we could never shoot, because "still" would never be true
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // runs once on STOP, everything off
    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        ramp.off();
        // in case they stopped while still holding create
        launcher.saveHives();
        launcher.stop();
    }
}
