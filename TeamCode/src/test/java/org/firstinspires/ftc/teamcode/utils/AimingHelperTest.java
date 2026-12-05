package org.firstinspires.ftc.teamcode.utils;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;

import org.junit.After;
import org.junit.Test;

public class AimingHelperTest {

    private final double savedEdge = ShooterConfig.HIVE_CENTER_TO_NEAR_EDGE_IN;
    private final double savedExit = ShooterConfig.SHOOTER_EXIT_OFFSET_IN;

    @After
    public void restore() {
        ShooterConfig.HIVE_CENTER_TO_NEAR_EDGE_IN = savedEdge;
        ShooterConfig.SHOOTER_EXIT_OFFSET_IN = savedExit;
    }

    @Test
    public void defaultsTakeSevenInchesOffTheCentreDistance() {
        assertEquals(7, ShooterConfig.HIVE_CENTER_TO_NEAR_EDGE_IN, 1e-9);
        assertEquals(0, ShooterConfig.SHOOTER_EXIT_OFFSET_IN, 1e-9);
        assertEquals(33, AimingHelper.shotDistanceFromCentre(40), 1e-9);
    }

    @Test
    public void exitOffsetAlsoComesOff() {
        ShooterConfig.SHOOTER_EXIT_OFFSET_IN = 2.5;
        assertEquals(30.5, AimingHelper.shotDistanceFromCentre(40), 1e-9);
    }

    @Test
    public void neverNegative() {
        assertEquals(0, AimingHelper.shotDistanceFromCentre(3), 1e-9);
    }

    @Test
    public void shotDistanceFromPoseUsesTheTurretAndTheCellMiddle() {
        AimingHelper aiming = new AimingHelper(true);
        // red starts with the audience cell up
        double cellX = aiming.getTargetX();
        double cellY = aiming.getTargetY();

        // facing +x (heading 0): turret sits TURRET_FORWARD_IN ahead and TURRET_LEFT_IN to the left (+y)
        // put the turret exactly 40 in straight below the cell
        double robotX = cellX - Constants.TURRET_FORWARD_IN;
        double robotY = cellY - 40 - Constants.TURRET_LEFT_IN;
        Pose pose = new Pose(robotX, robotY, 0);

        assertEquals(40, aiming.getDistance(pose), 1e-6);
        assertEquals(33, aiming.getShotDistance(pose), 1e-6);
    }
}
