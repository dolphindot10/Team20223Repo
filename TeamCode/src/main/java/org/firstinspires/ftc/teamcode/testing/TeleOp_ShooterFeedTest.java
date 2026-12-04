package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.SpindexerSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

// everything in TeleOp_ShooterSpotTest plus the spindexer and transfer
// 1. square / triangle = next ball is pollen / nectar
// 2. left stick left/right = spin the spindexer (up/down = transfer gap)
// 3. create button = ball is in place, yes/no
// 4. hold R2 = feed it, let go when it shoots. goes back to nectar
// 5. cross / circle = save that pollen / nectar shot
@TeleOp(name = "TeleOp_ShooterFeedTest", group = "Testing")
public class TeleOp_ShooterFeedTest extends TeleOp_ShooterSpotTest {

    SpindexerSubsystem spindexer = new SpindexerSubsystem();

    boolean ballReady = false;
    boolean lastNectar = true;
    boolean lastR2 = false;
    boolean lastCreate = false;
    String feedMessage = "pick a ball and spin it into place";

    // last shot of each ball: spot, rpm, hood, wheel gap, battery
    double[] pollenShot = null;
    double[] nectarShot = null;

    @Override
    public void init() {
        super.init();
        spindexer.init(hardwareMap);
    }

    @Override
    public void start() {
        shooter.setNectar(!pollenOnly);
    }

    @Override
    protected void feedControls() {
        // bigger direction wins so a diagonal push only does one thing
        double x = gamepad1.left_stick_x;
        double y = -gamepad1.left_stick_y;
        boolean sideways = Math.abs(x) > Math.abs(y);
        double spin = sideways && Math.abs(x) > 0.2 && !feeding ? x : 0;
        spindexer.spin(spin * Constants.SPINDEXER_POWER);
        if (!sideways && Math.abs(y) > 0.2 && !feeding) shooter.nudgeTransfer(y * TestConstants.TRANSFER_STEP);

        // if anything changed, check the ball again
        if (gamepad1.share && !lastCreate && !feeding) ballReady = !ballReady;
        if (spin != 0 || shooter.isNectar() != lastNectar) ballReady = false;

        boolean r2 = gamepad1.right_trigger > 0.5;
        if (r2 && !lastR2) startShot();
        if (feeding && (!wheelOn || rpm == 0)) cancelShot();
        if (!r2 && feeding) endShot();
        shooter.feed(feeding);

        lastNectar = shooter.isNectar();
        lastCreate = gamepad1.share;
        lastR2 = r2;
    }

    private void startShot() {
        if (!shooter.hasTransfer()) {
            feedMessage = Constants.TRANSFER_MOTOR_NAME + " NOT IN CONFIG";
        } else if (!ballReady) {
            feedMessage = "press create when the ball is in place";
        } else if (!wheelOn || rpm == 0) {
            feedMessage = "turn the flywheel on first";
        } else if (!shooter.gapsSet()) {
            feedMessage = "set the " + (shooter.isNectar() ? "NECTAR" : "POLLEN") + " wheel gap and transfer gap first";
        } else {
            feeding = true;
            feedMessage = "feeding, let go when it shoots";
            double[] shot = {spot, rpm, shooter.getHood(), shooter.getMover(), volts()};
            if (shooter.isNectar()) nectarShot = shot;
            else pollenShot = shot;
        }
    }

    // flywheel stopped while feeding, so it wasnt a real shot
    private void cancelShot() {
        if (shooter.isNectar()) nectarShot = null;
        else pollenShot = null;
        endShot();
        feedMessage = "flywheel stopped, check the ball";
    }

    private void endShot() {
        feeding = false;
        ballReady = false;
        // back to the default ball
        shooter.setNectar(!pollenOnly);
        feedMessage = pollenOnly ? "shot done" : "shot done, back to nectar";
    }

    // saves the last shot of that ball, even if we changed stuff after
    @Override
    protected void save(boolean nectar) {
        double[] shot = nectar ? nectarShot : pollenShot;
        if (shot == null) {
            message = "NOT saved, shoot a " + (nectar ? "NECTAR" : "POLLEN") + " first";
            return;
        }
        write(nectar, (int) shot[0], shot[1], shot[2], shot[3], shot[4]);
        if (message.startsWith("NOT")) message += ", then shoot again";
    }

    @Override
    protected void showExtra() {
        telemetry.addData("BALL", ballReady ? "IN PLACE" : "not in place");
        telemetry.addData("FEED", feedMessage);
        telemetry.addData("Transfer gap", servoText(shooter.hasTransferServo(), shooter.getTransfer()));
        telemetry.addData("Spindexer", spindexer.isConnected() ? "ok" : "NOT IN CONFIG");
    }

    @Override
    public void stop() {
        super.stop();
        spindexer.stop();
    }
}
