package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.utils.Constants.BACK_LEFT_MOTOR_NAME;
import static org.firstinspires.ftc.teamcode.utils.Constants.BACK_LEFT_REVERSED;
import static org.firstinspires.ftc.teamcode.utils.Constants.BACK_RIGHT_MOTOR_NAME;
import static org.firstinspires.ftc.teamcode.utils.Constants.BACK_RIGHT_REVERSED;
import static org.firstinspires.ftc.teamcode.utils.Constants.FRONT_LEFT_MOTOR_NAME;
import static org.firstinspires.ftc.teamcode.utils.Constants.FRONT_LEFT_REVERSED;
import static org.firstinspires.ftc.teamcode.utils.Constants.FRONT_RIGHT_MOTOR_NAME;
import static org.firstinspires.ftc.teamcode.utils.Constants.FRONT_RIGHT_REVERSED;
import static org.firstinspires.ftc.teamcode.utils.Constants.PINPOINT_FRONT_FLIPPED;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    //DRIVETRAIN
    // names from the driver hub
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                // has to match the config on the phone exactly
                c.frontLeftName.set(FRONT_LEFT_MOTOR_NAME);
                c.backLeftName.set(BACK_LEFT_MOTOR_NAME);
                c.frontRightName.set(FRONT_RIGHT_MOTOR_NAME);
                c.backRightName.set(BACK_RIGHT_MOTOR_NAME);

                // comes from utils/Constants MOTOR DIRECTIONS, only change it there
                c.frontLeftDirection.set(FRONT_LEFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(BACK_LEFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(FRONT_RIGHT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(BACK_RIGHT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
    );

    //LOCALIZER
    // from PinpointTuner on the robot
    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint"); // control hub I2C bus 2
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                // how far the pods are from robot center in inches
                // turning the front around flips both offsets and both directions
                double flip = PINPOINT_FRONT_FLIPPED ? -1 : 1;
                c.xPodOffset.set(flip * -2.7800128966804567);
                c.yPodOffset.set(flip * 5.948307908426119);
                c.xPodDirection.set(PINPOINT_FRONT_FLIPPED
                        ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(PINPOINT_FRONT_FLIPPED
                        ? GoBildaPinpointDriver.EncoderDirection.FORWARD : GoBildaPinpointDriver.EncoderDirection.REVERSED);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            }
    );

    //FORESIGHT
    // numbers from pedros test bot not ours  run ForesightTuner and paste over all of this
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                // how hard it pushes back onto the path
                Controller primaryTranslationalForward = Controller.proportional(0.3);
                Controller secondaryTranslationalForward = Controller.proportional(0.1);
                Controller primaryTranslationalLateral = Controller.proportional(0.3);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1);

                // soft when close harder when its more than 2.5 in off
                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                // slowing down at the end of a path
                c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
                c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));

                // keeps it facing the right way
                c.headingFeedback.set(Controller.proportional(5.258721785960744));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));

                // how far it slides when it brakes
                c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));

                // top speed and how fast it slows on its own  inches per sec
                c.maxAchievableForwardVelocity.set(72.72923108818539);
                c.maxAchievableStrafeVelocity.set(52.34323936525474);
                c.naturalForwardDeceleration.set(85.01144677379789);
                c.naturalStrafeDeceleration.set(104.49787535782846);
            }
    );

    // every opmode calls this to get the follower
    public static Follower create(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h, localizerConfig), new Mecanum(h, drivetrainConfig), new Foresight(foresightConfig));
    }
}
