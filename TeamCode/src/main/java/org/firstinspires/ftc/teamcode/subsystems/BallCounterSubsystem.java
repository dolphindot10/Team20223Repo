package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.utils.Constants;

// counts the balls inside the robot with the distance sensor by the intake
public class BallCounterSubsystem {
    // measures how far the nearest thing is
    // it shoots a laser and times the bounce, so it knows how far something is
    private DistanceSensor sensor;

    // closer than this = theres a ball
    private double nearCm = Constants.BALL_NEAR_CM;
    // the last reading
    private double distanceCm = 0;
    // true while a ball is in front of the sensor
    // this stays true the whole time one ball passes, so one ball = one count
    private boolean ballThere = false;
    // how many balls we think are inside
    // int = a whole number. you cant have half a ball
    private int count = 0;

    // was the intake button held last loop
    private boolean heldBefore = false;
    // true = driver pressed again at 4, so keep intaking
    private boolean keepGoing = false;

    // runs once on INIT
    public void init(HardwareMap hwMap) {
        // find the sensor, null if its not in the config
        sensor = hwMap.tryGet(DistanceSensor.class, Constants.BALL_DISTANCE_NAME);
    }

    // runs every loop. needs the intake power to know if balls go in or out
    // intakePower is + when pulling in, - when spitting out, 0 when stopped
    public void update(double intakePower) {
        // no sensor, no counting
        if (sensor == null) return;

        // take a reading
        // CM = centimeters. about 2.5 cm is an inch
        distanceCm = sensor.getDistance(DistanceUnit.CM);

        // remember what it was before this reading
        boolean was = ballThere;
        // something is close, so its a ball
        // example with 8: reads 5, so theres a ball
        if (distanceCm < nearCm) ballThere = true;
        // it has to get a bit farther before its gone, so a shaky reading doesnt count twice
        // example with 8 + 2: 9 doesnt change anything, 11 means its gone
        else if (distanceCm > nearCm + Constants.BALL_GONE_EXTRA_CM) ballThere = false;

        // a new ball showed up while intaking = +1. Math.min keeps it from going over 4
        // && = and. ball is there now, wasnt there before, and we are pulling in
        if (ballThere && !was && intakePower > 0) count = Math.min(Constants.MAX_BALLS, count + 1);
        // a ball left while spitting out = -1. Math.max keeps it from going under 0
        // the other way around: it was there, now its gone, and we are spitting out
        if (!ballThere && was && intakePower < 0) count = Math.max(0, count - 1);
    }

    // says if the intake can run. held = is the driver holding the button
    // stops at 4. let go and hold again and it keeps going
    // example: 4 balls and still holding = stop. let go, hold again = goes
    public boolean canIntake(boolean held) {
        // the button was just pressed
        // held now but not last loop = the exact moment they pressed it
        if (held && !heldBefore) keepGoing = true;
        // two lines || mean or. let go, or not full = back to normal
        if (!held || !isFull()) keepGoing = false;
        // remember for the next loop
        heldBefore = held;
        // run if its held, and we either have room or the driver pressed again
        // gives back true (run it) or false (stop it)
        return held && (!isFull() || keepGoing);
    }

    // true at 4 balls
    // >= means 4 or more
    public boolean isFull() {
        return count >= Constants.MAX_BALLS;
    }

    // other files use this to read the count
    public int getCount() {
        return count;
    }

    // triangle and shooting use this to set it back to 0
    public void setCount(int balls) {
        count = balls;
    }

    // for the test screen, so you can see what the sensor sees
    public double getDistanceCm() {
        return distanceCm;
    }

    // is there a ball in front of the sensor right now
    public boolean seesBall() {
        return ballThere;
    }

    // what BALL_NEAR_CM is set to right now
    public double getNearCm() {
        return nearCm;
    }

    // BallCounterTest changes this live to find the best number
    public void setNearCm(double cm) {
        // cant be less than 0
        nearCm = Math.max(0, cm);
    }

    // false = not in the config
    public boolean isConnected() {
        return sensor != null;
    }
}
