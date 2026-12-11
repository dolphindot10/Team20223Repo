package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.BallColorSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.DriveToSpot;

// shared by the 4 shooting autos: move off the wall to the spot, face the hive,
// shoot the 4 preloads with the lookup table, then park in our loading zone
// INIT: dpad up/down = seconds to wait before shooting
public abstract class Auto_ShootBase extends OpMode {

    private final boolean isRed;
    private final boolean far; // true = start on the far wall

    private final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final TransferSubsystem transfer = new TransferSubsystem();
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem();
    private final AimingHelper aiming = new AimingHelper(true);
    private final DriveToSpot driver = new DriveToSpot();
    private final BallColorSubsystem color = new BallColorSubsystem();

    // one ball: line a slot up (transfer open), check yellow, close, shoot, open, next slot
    private enum Step { ALIGN, CHECK, CLOSE, FEED, OPEN }
    private Step step = Step.ALIGN;
    private int emptySlots = 0;
    private final ElapsedTime stepTimer = new ElapsedTime();

    private enum State { DRIVE, SHOOT, PARK, DONE }

    private Pose[] parkRoute;
    private int parkLeg = 0;
    private final ElapsedTime legTimer = new ElapsedTime();

    private State state = State.DRIVE;
    private int waitSec;
    private int ballsShot = 0;
    private int lastSlot = 0;
    private String note = "";
    private boolean lastUp = false;
    private boolean lastDown = false;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime ballTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    protected Auto_ShootBase(boolean isRed, boolean far) {
        this.isRed = isRed;
        this.far = far;
    }

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drivetrain.init(hardwareMap);
        localization.init(hardwareMap);
        shooter.init(hardwareMap);
        transfer.init(hardwareMap); // opens it
        color.init(hardwareMap);
        spindexer.init(hardwareMap);

        aiming.setAlliance(isRed);
        // the cell on our side. if its down at the start we wait for a tip
        boolean startsUp = aiming.isFarCellUp() == far;
        if (!startsUp) aiming.hiveTipped();
        waitSec = startsUp ? 0 : (int) Constants.TC3_TIP_WAIT_SEC;
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up && !lastUp) waitSec = Math.min(20, waitSec + 1);
        if (gamepad1.dpad_down && !lastDown) waitSec = Math.max(0, waitSec - 1);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        spindexer.update();

        telemetry.addData("Auto", "%s, %s wall start", isRed ? "RED" : "BLUE", far ? "FAR" : "AUDIENCE");
        telemetry.addLine("Wait before shooting: " + waitSec + " s (dpad up/down)");
        telemetry.addLine("back touching the wall, front facing the hive");
        telemetry.addLine("spindexer slot 1 at the intake BEFORE init");
        if (!localization.isConnected()) telemetry.addLine("NO PINPOINT, auto wont move");
        if (!color.isConnected()) telemetry.addLine("MISSING: " + Constants.TRANSFER_COLOR_NAME + ", shoots every slot without checking");
        if (!drivetrain.isConnected()) telemetry.addLine("MISSING: " + drivetrain.missingMotors());
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
        telemetry.update();
    }

    @Override
    public void start() {
        double[] s = Constants.SHOOT_START;
        Pose spot = DriveToSpot.spot(isRed, far, s);
        Pose start = new Pose(spot.x(), spot.y(), Math.toRadians(far ? 270 : 90));
        localization.setPose(start);
        driver.start(start, DriveToSpot.spot(isRed, far, Constants.SHOOT_SPOT));
        matchTimer.reset();
        ballTimer.reset();
        lastSlot = spindexer.getSlot();
    }

    @Override
    public void loop() {
        // without the pinpoint we dont know where we are, so stay put
        if (!localization.isConnected()) {
            telemetry.addLine("NO PINPOINT, nothing to do");
            telemetry.update();
            return;
        }
        localization.update();
        Pose pose = localization.pose();
        double distance = aiming.getDistance(pose);
        double turn = aiming.getRobotTurn(pose);

        if (state == State.DRIVE || state == State.SHOOT) {
            if (Constants.SPOT_RPM > 0) shooter.setRpm(Constants.SPOT_RPM);
            else shooter.aimAt(distance);
        }
        shooter.update();

        switch (state) {
            case DRIVE:
                boolean arrived = driver.drive(drivetrain, pose, turn);
                if (driver.goingWrongWay(pose) || Math.abs(turn) > Constants.SHOOT_AUTO_SPUN_DEG) {
                    finish("WRONG WAY, check wheels and pinpoint");
                } else if (arrived || matchTimer.seconds() > Constants.SHOOT_AUTO_DRIVE_SEC) {
                    drivetrain.stop();
                    state = State.SHOOT;
                    ballTimer.reset();
                }
                break;

            case SHOOT:
                shoot(pose, distance, turn);
                break;

            case PARK:
                park(pose);
                break;

            case DONE:
                break;
        }

        spindexer.update();
        Auto_TC3.lastPose = pose;

        telemetry.addData("State", state);
        telemetry.addData("Balls shot", "%d  (%s, sensor sees %s)", ballsShot, step, color.getColor());
        telemetry.addData("Note", note);
        telemetry.addData("Distance", "%.1f in, %.1f deg off", distance, turn);
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", shooter.getActualRpm(), shooter.getTargetRpm());
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    private void shoot(Pose pose, double distance, double turn) {
        // wheels stay off from here so it cant drive away
        boolean canHit = Math.abs(turn) <= Constants.TC3_AIM_DEG
                && driver.distance(pose) <= Constants.SPOT_CLOSE_ENOUGH_IN
                && (Constants.SPOT_RPM > 0 || shooter.inRange(distance));
        color.update();
        // flywheel is already spinning, waiting just holds the first ball
        if (matchTimer.seconds() < waitSec) {
            stepTimer.reset();
        } else {
            switch (step) {
                case ALIGN:
                    // transfer stays open while the spindexer turns
                    if (spindexer.isSettled()) next(Step.CHECK);
                    break;

                case CHECK:
                    // no color sensor = just try every slot
                    if (!color.isConnected() || color.getColor().equals("YELLOW")) {
                        emptySlots = 0;
                        transfer.setClosed(true);
                        next(Step.CLOSE);
                    } else if (stepTimer.seconds() > Constants.COLOR_WAIT_SEC) {
                        emptySlots++;
                        spindexer.step(1);
                        next(Step.ALIGN);
                    }
                    break;

                case CLOSE:
                    // squeeze first, then fire when its at speed (or anyway after a while)
                    boolean squeezed = stepTimer.seconds() >= TransferSubsystem.GRIP_SEC;
                    boolean ready = canHit && shooter.isReady();
                    boolean waitedLong = canHit && stepTimer.seconds() >= Constants.TC3_READY_TIMEOUT_SEC;
                    if (squeezed && (ready || waitedLong)) {
                        transfer.runManual(Constants.TRANSFER_POWER);
                        next(Step.FEED);
                    }
                    break;

                case FEED:
                    if (stepTimer.seconds() >= TransferSubsystem.FEED_SEC) {
                        transfer.runManual(0);
                        transfer.setClosed(false);
                        ballsShot++;
                        next(Step.OPEN);
                    }
                    break;

                case OPEN:
                    if (stepTimer.seconds() >= Constants.TRANSFER_OPEN_SEC
                            && ballsShot < Constants.SPINDEXER_SLOTS) {
                        spindexer.step(1);
                        next(Step.ALIGN);
                    }
                    break;
            }
        }

        if (ballsShot >= Constants.SPINDEXER_SLOTS) {
            if (step == Step.OPEN && stepTimer.seconds() >= Constants.TRANSFER_OPEN_SEC) startPark(pose, "shot all 4");
        } else if (emptySlots >= Constants.SPINDEXER_SLOTS) {
            startPark(pose, "empty after " + ballsShot);
        } else if (matchTimer.seconds() >= Constants.SHOOT_PARK_BY_SEC) {
            startPark(pose, canHit ? "out of time" : "never lined up or out of table range");
        }
    }

    private void next(Step s) {
        step = s;
        stepTimer.reset();
    }

    // red audience start goes around the hive, red far goes straight. blue is the same turned around
    private void startPark(Pose pose, String why) {
        note = why;
        transfer.stop();
        spindexer.stop();
        shooter.stop();
        boolean longWay = isRed != far;
        double[][] red = longWay ? new double[][]{Constants.PARK_WAYPOINT, Constants.PARK_SPOT}
                : new double[][]{Constants.PARK_SPOT};
        parkRoute = new Pose[red.length];
        for (int i = 0; i < red.length; i++) {
            parkRoute[i] = isRed ? new Pose(red[i][0], red[i][1]) : new Pose(144 - red[i][0], 144 - red[i][1]);
        }
        parkLeg = 0;
        driver.start(pose, parkRoute[0]);
        legTimer.reset();
        state = State.PARK;
    }

    // one spot at a time, keeps the heading it has
    private void park(Pose pose) {
        boolean there = driver.drive(drivetrain, pose, 0);
        if (driver.goingWrongWay(pose)) {
            finish("WRONG WAY while parking");
        } else if (there || legTimer.seconds() > Constants.PARK_LEG_TIMEOUT_SEC) {
            parkLeg++;
            if (parkLeg >= parkRoute.length) {
                finish(note + ", parked");
            } else {
                driver.start(pose, parkRoute[parkLeg]);
                legTimer.reset();
            }
        }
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
