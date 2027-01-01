package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.utils.Constants;

public class BallCounterSubsystem {
    private DistanceSensor sensor;

    private double nearCm = Constants.BALL_NEAR_CM;
    private double distanceCm = 0;
    private boolean ballThere = false;
    private int count = 0;

    private boolean heldBefore = false;
    private boolean keepGoing = false;

    public void init(HardwareMap hwMap) {
        sensor = hwMap.tryGet(DistanceSensor.class, Constants.BALL_DISTANCE_NAME);
    }

    public void update(double intakePower) {
        if (sensor == null) return;

        distanceCm = sensor.getDistance(DistanceUnit.CM);

        boolean was = ballThere;
        if (distanceCm < nearCm) ballThere = true;
        else if (distanceCm > nearCm + Constants.BALL_GONE_EXTRA_CM) ballThere = false;

        if (ballThere && !was && intakePower > 0) count = Math.min(Constants.MAX_BALLS, count + 1);
        if (!ballThere && was && intakePower < 0) count = Math.max(0, count - 1);
    }

    public boolean canIntake(boolean held) {
        if (held && !heldBefore) keepGoing = true;
        if (!held || !isFull()) keepGoing = false;
        heldBefore = held;
        return held && (!isFull() || keepGoing);
    }

    public boolean isFull() {
        return count >= Constants.MAX_BALLS;
    }

    public int getCount() {
        return count;
    }

    public void setCount(int balls) {
        count = balls;
    }

    public double getDistanceCm() {
        return distanceCm;
    }

    public boolean seesBall() {
        return ballThere;
    }

    public double getNearCm() {
        return nearCm;
    }

    public void setNearCm(double cm) {
        nearCm = Math.max(0, cm);
    }

    public boolean isConnected() {
        return sensor != null;
    }
}
