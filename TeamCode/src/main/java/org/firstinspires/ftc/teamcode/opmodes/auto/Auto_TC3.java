package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.Constants;

// test case 3: partner shoots 4 and tips the hive, we tip it again
// start on the far wall, shoot preloads, grab the garden, shoot again, park
// turret stays straight, the robot faces the hive
// INIT: cross = blue, circle = red
@Autonomous(name = "Auto_TC3", group = "Autonomous")
public class Auto_TC3 extends OpMode {

    enum State {
        DRIVE_TO_SHOOT,
        WAIT_FOR_TIP,
        SHOOT_PRELOADS,
        DRIVE_TO_GARDEN,
        SWEEP_GARDEN,
        DRIVE_BACK,
        SHOOT_GARDEN,
        PARK,
        DONE
    }

    // teleop can start from here instead of guessing
    public static Pose lastPose = null;

    Follower follower;
    ShooterSubsystem shooter = new ShooterSubsystem();
    TurretSubsystem turret = new TurretSubsystem();
    TransferSubsystem transfer = new TransferSubsystem();
    IntakeSubsystem intake = new IntakeSubsystem();
    SpindexerSubsystem spindexer = new SpindexerSubsystem();
    AimingHelper aiming = new AimingHelper(true);

    boolean isRed = true;
    State state;
    ElapsedTime matchTimer = new ElapsedTime();
    ElapsedTime stateTimer = new ElapsedTime();
    ElapsedTime ballTimer = new ElapsedTime(); // time spent on the current ball
    ElapsedTime loopTimer = new ElapsedTime();

    // counts balls as the spindexer moves to the next slot
    int ballsShot = 0;
    int lastSlot = 0;
    String shotNote = "";

    Path toShoot, toGarden, sweep, backToShoot, toPark;

    @Override
    public void init() {
        // one read per loop for every hub
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        shooter.init(hardwareMap);
        turret.init(hardwareMap);
        transfer.init(hardwareMap);
        spindexer.init(hardwareMap);
        intake.init(hardwareMap);
        turret.center();

        // if pedro cant start (like no pinpoint in the config), show why instead of crashing
        try {
            follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        } catch (Exception e) {
            follower = null;
            pedroError = e.getMessage();
        }
    }

    String pedroError = null;

    @Override
    public void init_loop() {
        // pick alliance before start
        if (gamepad1.cross) isRed = false;
        if (gamepad1.circle) isRed = true;

        // keep pedro on the start spot so switching alliance moves it too
        if (follower != null) follower.setPose(spot(Constants.TC3_START));

        telemetry.addData("Alliance", isRed ? "RED (cross = blue)" : "BLUE (circle = red)");
        telemetry.addData("Pedro", follower == null ? "NOT SET UP, auto wont move" : "ok");
        if (pedroError != null) telemetry.addData("Why", pedroError);
        telemetry.addLine("put the robot on the far wall start spot");
        telemetry.addLine("put spindexer slot 1 at the intake BEFORE init");
        spindexer.update();
        telemetry.update();
    }

    @Override
    public void start() {
        aiming.setAlliance(isRed);

        // we never shoot the cell that starts up, the partner does
        // so aim at the one that comes up after their tip
        aiming.hiveTipped();

        buildPaths();
        matchTimer.reset();
        goTo(State.DRIVE_TO_SHOOT, toShoot);
    }

    @Override
    public void loop() {
        if (follower == null) {
            telemetry.addLine("pedro not set up, nothing to do");
            telemetry.update();
            return;
        }

        follower.update();
        Pose pose = follower.pose();

        // flywheel tracks the distance the whole auto
        double distance = aiming.getDistance(pose);
        shooter.aimAt(distance);
        shooter.update();

        switch (state) {
            case DRIVE_TO_SHOOT:
                if (!follower.isBusy()) goTo(State.WAIT_FOR_TIP, null);
                break;

            case WAIT_FOR_TIP:
                // no way to see the tip, just give the partner time
                if (stateTimer.seconds() >= Constants.TC3_TIP_WAIT_SEC) goTo(State.SHOOT_PRELOADS, null);
                break;

            case SHOOT_PRELOADS:
                if (shoot(distance)) {
                    // running late, skip the garden and just park
                    if (matchTimer.seconds() >= Constants.TC3_SKIP_GARDEN_AFTER_SEC) {
                        goTo(State.PARK, toPark);
                    } else {
                        goTo(State.DRIVE_TO_GARDEN, toGarden);
                    }
                }
                break;

            case DRIVE_TO_GARDEN:
                if (!follower.isBusy()) {
                    intake.setPower(Constants.TC3_INTAKE_POWER);
                    goTo(State.SWEEP_GARDEN, sweep);
                }
                break;

            case SWEEP_GARDEN:
                if (!follower.isBusy()) {
                    intake.stop();
                    goTo(State.DRIVE_BACK, backToShoot);
                }
                break;

            case DRIVE_BACK:
                if (!follower.isBusy()) goTo(State.SHOOT_GARDEN, null);
                break;

            case SHOOT_GARDEN:
                if (shoot(distance)) {
                    // if 8 balls was enough the hive tipped again
                    aiming.hiveTipped();
                    goTo(State.PARK, toPark);
                }
                break;

            case PARK:
                if (!follower.isBusy()) goTo(State.DONE, null);
                break;

            case DONE:
                break;
        }

        spindexer.update();
        lastPose = pose;

        telemetry.addData("State", state);
        telemetry.addData("Match time", "%.1f", matchTimer.seconds());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Target cell", aiming.isFarCellUp() ? "far" : "audience");
        telemetry.addData("Distance", "%.1f in (in range %b)", distance, shooter.inRange(distance));
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", shooter.getActualRpm(), shooter.getTargetRpm());
        telemetry.addData("Off from hive", "%.1f deg", aiming.getRobotTurn(pose));
        telemetry.addData("Last shot", shotNote);
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
        transfer.stop();
        intake.stop();
        spindexer.stop();
    }

    // shoots one slot at a time until all of them are out or we run out of time
    // returns true when its done
    boolean shoot(double distance) {
        boolean facingHive = Math.abs(aiming.getRobotTurn(follower.pose())) <= Constants.TC3_AIM_DEG;
        boolean canHit = shooter.inRange(distance) && facingHive;
        boolean ready = canHit && shooter.isReady();
        boolean waitedLong = ballTimer.seconds() >= Constants.TC3_READY_TIMEOUT_SEC;

        // cant hit from here, dont waste the balls
        if (!canHit && waitedLong) {
            shotNote = "skipped, out of range or not facing the hive";
            transfer.stop();
            return true;
        }

        // fire when ready, or anyway after waiting a while
        transfer.update(spindexer, canHit, ready || waitedLong);

        // slot moved on = a ball went out
        if (spindexer.getSlot() != lastSlot) {
            lastSlot = spindexer.getSlot();
            ballsShot++;
            ballTimer.reset();
        }

        if (ballsShot >= Constants.SPINDEXER_SLOTS || stateTimer.seconds() >= Constants.TC3_FEED_SEC) {
            shotNote = "shot " + ballsShot + " balls";
            transfer.stop();
            spindexer.goToIntake();
            return true;
        }
        return false;
    }

    // switch state, start its path if it has one
    void goTo(State next, Path path) {
        state = next;
        stateTimer.reset();
        ballTimer.reset();
        ballsShot = 0;
        lastSlot = spindexer.getSlot();
        if (path != null) follower.follow(path);
    }

    void buildPaths() {
        Pose start = spot(Constants.TC3_START);
        Pose shootSpot = spot(Constants.TC3_SHOOT);
        Pose gardenIn = spot(Constants.TC3_GARDEN_IN);
        Pose gardenOut = spot(Constants.TC3_GARDEN_OUT);
        Pose park = spot(Constants.TC3_PARK);

        toShoot = line(start, shootSpot).linear(start, shootSpot);

        // curves go down the left lane so we stay away from the hive
        toGarden = curve(shootSpot, point(Constants.TC3_TO_GARDEN_C1), point(Constants.TC3_TO_GARDEN_C2), gardenIn)
                .linear(shootSpot, gardenIn);
        sweep = line(gardenIn, gardenOut).linear(gardenIn, gardenOut);
        backToShoot = curve(gardenOut, point(Constants.TC3_FROM_GARDEN_C1), point(Constants.TC3_FROM_GARDEN_C2), shootSpot)
                .linear(gardenOut, shootSpot);
        toPark = line(shootSpot, park).linear(shootSpot, park);
    }

    // red spot {x, y, heading deg} -> pose for our alliance
    // blue is red turned around the middle of the field
    Pose spot(double[] red) {
        if (isRed) return new Pose(red[0], red[1], Math.toRadians(red[2]));
        return new Pose(144 - red[0], 144 - red[1], Math.toRadians(red[2] + 180));
    }

    // same thing for control points (no heading)
    Pose point(double[] red) {
        if (isRed) return new Pose(red[0], red[1]);
        return new Pose(144 - red[0], 144 - red[1]);
    }
}
