package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// everything by hand, no pinpoint, no auto aim. one ps5 controller (gamepad1)
// left stick drive/strafe, right stick turn, R1 slow
// R2 intake in, L2 intake out
// square transfer up, cross transfer back
// dpad left/right spin the spindexer
// triangle flywheel on/off, dpad up/down rpm +/-100, circle stops everything
@TeleOp(name = "TeleOp_Simple", group = "Competition")
public class TeleOp_Simple extends OpMode {

    private final MecanumDriveSubsystem drivetrain = new MecanumDriveSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final TransferSubsystem transfer = new TransferSubsystem();
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();

    private boolean flywheelOn = false;
    private double flywheelRpm = Constants.BASE_SHOOTER_RPM;

    // last loop's buttons so one press = one step
    private boolean lastTriangle = false;
    private boolean lastUp = false;
    private boolean lastDown = false;

    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drivetrain.init(hardwareMap);
        intake.init(hardwareMap);
        transfer.init(hardwareMap);
        spindexer.init(hardwareMap);
        shooter.init(hardwareMap);

        showMissing();
        telemetry.update();
    }

    @Override
    public void loop() {
        // DRIVE
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double turn = deadband(gamepad1.right_stick_x);
        double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
        drivetrain.driveRobotCentric(forward, strafe, turn, speed);

        // INTAKE
        if (gamepad1.right_trigger > 0.1) {
            intake.runActive(getRuntime());
        } else if (gamepad1.left_trigger > 0.1) {
            intake.runReverse();
        } else {
            intake.stop();
        }

        // TRANSFER
        if (gamepad1.square) {
            transfer.runManual(TransferSubsystem.FEED_POWER);
        } else if (gamepad1.cross) {
            transfer.runManual(-TransferSubsystem.FEED_POWER);
        } else {
            transfer.runManual(0);
        }

        // SPINDEXER (only spins while held)
        if (gamepad1.dpad_right) {
            spindexer.spin(Constants.SPINDEXER_POWER);
        } else if (gamepad1.dpad_left) {
            spindexer.spin(-Constants.SPINDEXER_POWER);
        } else {
            spindexer.spin(0);
        }

        // FLYWHEEL
        if (gamepad1.triangle && !lastTriangle) flywheelOn = !flywheelOn;
        if (gamepad1.dpad_up && !lastUp) flywheelRpm = Math.min(5500, flywheelRpm + 100);
        if (gamepad1.dpad_down && !lastDown) flywheelRpm = Math.max(0, flywheelRpm - 100);
        if (gamepad1.circle) flywheelOn = false;
        lastTriangle = gamepad1.triangle;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        if (flywheelOn) {
            shooter.setRpm(flywheelRpm);
        } else {
            shooter.stop();
        }

        showMissing();
        telemetry.addData("Flywheel", "%s, target %.0f", flywheelOn ? "ON" : "off", flywheelRpm);
        // one of these stuck at 0 while on = check that encoder cable, turn it off
        telemetry.addData("Left / right rpm", "%.0f / %.0f", shooter.getMotor1Rpm(), shooter.getMotor2Rpm());
        telemetry.addData("Loop ms", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        intake.stop();
        transfer.stop();
        spindexer.stop();
        shooter.stop();
    }

    // small stick drift counts as 0
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    // warn about anything not in the config
    private void showMissing() {
        if (!intake.isConnected()) telemetry.addLine("MISSING: intake motor");
        if (!transfer.isConnected()) telemetry.addLine("MISSING: transfer motor");
        if (!spindexer.isConnected()) telemetry.addLine("MISSING: a spindexer servo");
        if (!shooter.isConnected()) telemetry.addLine("MISSING: a flywheel motor");
    }
}
