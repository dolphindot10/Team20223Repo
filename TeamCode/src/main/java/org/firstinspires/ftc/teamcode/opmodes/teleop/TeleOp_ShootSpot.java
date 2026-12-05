package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.DriveToSpot;

// same controls as TeleOp_SimpleRed/Blue, but we always shoot from one spot
// controller 2 L1 drives to the spot on our side and faces the hive
// INIT: controller 1 X = blue, B = red
@TeleOp(name = "TeleOp_ShootSpot", group = "Competition")
public class TeleOp_ShootSpot extends TeleOp_SimpleBase {

    private final DriveToSpot driver = new DriveToSpot();

    public TeleOp_ShootSpot() {
        super(true);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) aiming.setAlliance(false);
        if (gamepad1.b) aiming.setAlliance(true);
        telemetry.addLine("controller 1: X = blue, B = red");
        super.init_loop();
    }

    private Pose spot() {
        return DriveToSpot.spot(aiming.isRed(), aiming.isFarCellUp(), Constants.SHOOT_SPOT);
    }

    @Override
    protected String cantStart(Pose pose) {
        if (DriveToSpot.hiveInTheWay(pose, spot())) return "HIVE IN THE WAY, drive around it first";
        driver.start(pose, spot());
        return null;
    }

    @Override
    protected boolean lineUp(Pose pose) {
        return driver.drive(drivetrain, pose, aiming.getRobotTurn(pose));
    }

    @Override
    protected String lineUpProblem(Pose pose) {
        if (driver.goingWrongWay(pose)) return "WRONG WAY, check wheels and pinpoint";
        return turnTimer.seconds() > Constants.SPOT_TIMEOUT_SEC ? "COULDNT GET THERE" : null;
    }

    // a fixed rpm only works from the spot
    @Override
    protected boolean inPlace(Pose pose) {
        boolean onSpot = Math.hypot(spot().x() - pose.x(), spot().y() - pose.y()) <= Constants.SPOT_CLOSE_ENOUGH_IN;
        return super.inPlace(pose) && (onSpot || fixedRpm() == 0);
    }

    @Override
    protected double fixedRpm() {
        return Constants.SPOT_RPM;
    }
}
