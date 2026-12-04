package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// check the drivetrain. robot centric, no pedro, no pinpoint needed
// sticks: left = drive and strafe, right x = turn
// hold right bumper = slow mode
// hold a face button = spin ONE wheel (to find a backwards motor)
//   square = front left, triangle = front right, cross = back left, circle = back right
// dpad up/down = wheel test power +/-0.1
@TeleOp(name = "TeleOp_DrivetrainTest", group = "Testing")
public class TeleOp_DrivetrainTest extends OpMode {

    MecanumDriveSubsystem drive = new MecanumDriveSubsystem();
    ElapsedTime loopTimer = new ElapsedTime();

    double wheelPower = TestConstants.WHEEL_TEST_POWER;

    // last loop's buttons so one press = one step
    boolean lastUp = false;
    boolean lastDown = false;

    @Override
    public void init() {
        drive.init(hardwareMap);
        show(0, 0, 0, "none");
    }

    @Override
    public void init_loop() {
        show(0, 0, 0, "none");
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_up && !lastUp) wheelPower = Math.min(1.0, wheelPower + 0.1);
        if (gamepad1.dpad_down && !lastDown) wheelPower = Math.max(0.1, wheelPower - 0.1);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);

        // one wheel button wins over the sticks
        int wheel = -1;
        if (gamepad1.square) wheel = 0;
        else if (gamepad1.triangle) wheel = 1;
        else if (gamepad1.cross) wheel = 2;
        else if (gamepad1.circle) wheel = 3;

        if (wheel >= 0) {
            drive.testWheel(wheel, wheelPower);
        } else {
            double speed = gamepad1.right_bumper ? Constants.SLOW_DRIVE_SPEED : 1.0;
            drive.driveRobotCentric(forward, strafe, rotate, speed);
        }

        String spinning = wheel < 0 ? "none" : new String[]{"front left", "front right", "back left", "back right"}[wheel];
        show(forward, strafe, rotate, spinning);
    }

    private void show(double forward, double strafe, double rotate, String spinning) {
        if (!drive.isConnected()) {
            telemetry.addLine("MISSING from the config: " + drive.missingMotors());
            telemetry.addLine("names have to match exactly, then save and activate the config");
        }
        telemetry.addData("Sticks", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, rotate);
        telemetry.addData("Slow (right bumper)", gamepad1.right_bumper ? "ON" : "off");
        telemetry.addData("One wheel", spinning);
        telemetry.addData("Wheel test power (dpad up/down)", "%.1f", wheelPower);
        telemetry.addData("RPM FL / FR", "%.0f / %.0f", drive.getRPMFrontLeft(), drive.getRPMFrontRight());
        telemetry.addData("RPM BL / BR", "%.0f / %.0f", drive.getRPMBackLeft(), drive.getRPMBackRight());
        telemetry.addData("Loop", "%.0f ms", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    // small stick drift counts as 0
    private double deadband(double stick) {
        return Math.abs(stick) < Constants.STICK_DEADBAND ? 0 : stick;
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
