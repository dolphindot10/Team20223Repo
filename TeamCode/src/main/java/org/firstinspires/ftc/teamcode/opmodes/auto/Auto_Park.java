package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.DriveToSpot;

// start in the corner facing the park spot, drive straight forward and stop. works for red and blue
// INIT on controller 1: dpad up/down = inches to drive
@Autonomous(name = "Auto_Park", group = "Autonomous")
public class Auto_Park extends OpMode {

    private final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem();
    private final LocalizationSubsystem localization = new LocalizationSubsystem();
    private final DriveToSpot driver = new DriveToSpot();

    private double inches = Constants.PARK_FORWARD_IN;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean done = false;
    private String note = "";
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drivetrain.init(hardwareMap);
        localization.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up && !lastUp) inches = Math.min(96, inches + 6);
        if (gamepad1.dpad_down && !lastDown) inches = Math.max(6, inches - 6);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        telemetry.addData("Drive forward", "%.0f in (%.1f ft), dpad up/down", inches, inches / 12);
        telemetry.addLine("front facing the park spot");
        if (!localization.isConnected()) telemetry.addLine("NO PINPOINT, drives by time instead");
        if (!drivetrain.isConnected()) telemetry.addLine("MISSING: " + drivetrain.missingMotors());
        telemetry.update();
    }

    @Override
    public void start() {
        // only care about going straight, so call where we start 0,0 facing +x
        Pose start = new Pose(0, 0, 0);
        localization.setPose(start);
        driver.start(start, new Pose(inches, 0));
        timer.reset();
    }

    @Override
    public void loop() {
        Pose pose = new Pose(0, 0, 0);
        if (!done) {
            if (localization.isConnected()) {
                localization.update();
                pose = localization.pose();
                // keep facing the same way while it drives
                double turnDeg = -Math.toDegrees(Math.atan2(Math.sin(pose.heading()), Math.cos(pose.heading())));
                boolean there = driver.drive(drivetrain, pose, turnDeg);
                if (driver.goingWrongWay(pose)) finish("WRONG WAY, check wheels and pinpoint");
                else if (there) finish("parked");
                else if (timer.seconds() > Constants.SPOT_TIMEOUT_SEC + inches / 12) finish("took too long, stopped");
            } else {
                // no pinpoint = just drive by time
                drivetrain.driveRobotCentric(Constants.PARK_BLIND_POWER, 0, 0, 1.0);
                if (timer.seconds() >= inches / 12 * Constants.PARK_BLIND_SEC_PER_FT) finish("drove by time");
            }
        } else if (localization.isConnected()) {
            localization.update();
            pose = localization.pose();
        }

        telemetry.addData("Target", "%.0f in", inches);
        telemetry.addData("Note", done ? note : "driving");
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    private void finish(String why) {
        note = why;
        done = true;
        drivetrain.stop();
    }

    @Override
    public void stop() {
        drivetrain.stop();
    }
}
