package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.HiveCoords;

// runs BOTH shooters and the indexer. aiming, picking the hive, and firing are in here
public class LauncherSubsystem {
    // the two shooters
    // both are the same kind of thing, they only have different numbers
    private final ShooterSubsystem pollen = ShooterSubsystem.pollen();
    private final ShooterSubsystem nectar = ShooterSubsystem.nectar();
    // both in a list, so a for loop can do the same thing to each
    // [] = a list
    private final ShooterSubsystem[] shooters = {pollen, nectar};
    // pushes the balls up
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    // red or blue, used for the save file
    private final String color;
    // the spots from Constants
    private final double[] audienceNormal, farNormal;
    // the spots we really use. player 2 can move these
    private double[] audienceHive, farHive;
    // true = moved but not saved yet
    private boolean hiveMoved = false;
    // shows on the screen if saving failed
    private String saveProblem = "";

    // the hive player 2 picked with square. null = use the closest one
    // double[] = a list of numbers. hive[0] is x, hive[1] is y
    private double[] lockedHive = null;
    // the hive we are aiming at right now
    private double[] hive;

    // triangle turns this on and off
    private boolean flywheelsOn = false;
    // rpm and degrees that player 2 added with the dpad
    private double trimRpm = 0;
    private double nudgeDeg = 0;

    // timers in seconds. fire held, gate open, speed too low, balls feeding
    private double heldSec = 0;
    private double openSec = 0;
    private double slowSec = 0;
    private double firedSec = 0;
    // when fire last ran
    private long lastNs = 0;

    // picks the red or blue hive spots
    // constructor. TeleOp_Red gives true, TeleOp_Blue gives false
    public LauncherSubsystem(boolean isRed) {
        color = isRed ? "red" : "blue";
        audienceNormal = isRed ? Constants.RED_AUDIENCE_HIVE : Constants.BLUE_AUDIENCE_HIVE;
        farNormal = isRed ? Constants.RED_FAR_HIVE : Constants.BLUE_FAR_HIVE;
        // clone = a copy. so moving the spot doesnt change the number in Constants
        audienceHive = audienceNormal.clone();
        farHive = farNormal.clone();
        hive = audienceHive;
    }

    // find all the hardware
    public void init(HardwareMap hwMap) {
        for (ShooterSubsystem s : shooters) s.init(hwMap);
        indexer.init(hwMap);

        // use the saved spots if there are any
        // the name ends up like red_audience or blue_far
        audienceHive = HiveCoords.load(color + "_audience", audienceNormal);
        farHive = HiveCoords.load(color + "_far", farNormal);
        hive = audienceHive;
    }

    // for each shooter, close its gate
    // runs on START. s is pollen first, then nectar
    public void closeGates() {
        for (ShooterSubsystem s : shooters) s.closeGate();
    }

    // picks the hive and points both turrets. call every loop
    public void aim(Pose pose) {
        // player 2 picked one, use that. if not, use the closest
        // if we dont know where we are, it keeps the last hive
        if (lockedHive != null) hive = lockedHive;
        else if (pose != null) hive = closest(pose);

        // each shooter does its own math from its own spot
        // trim and nudge are the same for both shooters
        for (ShooterSubsystem s : shooters) s.update(pose, hive, flywheelsOn, trimRpm, nudgeDeg);
    }

    // measures to both hives and gives back the closer one
    private double[] closest(Pose pose) {
        // hypot = straight line distance
        double audience = Math.hypot(audienceHive[0] - pose.x(), audienceHive[1] - pose.y());
        double far = Math.hypot(farHive[0] - pose.x(), farHive[1] - pose.y());
        // audience shorter (or the same)? use it. if not, use far
        return audience <= far ? audienceHive : farHive;
    }

    // square. first press = the other hive, second press = back to closest
    public void swapHive() {
        if (lockedHive != null) lockedHive = null;
        // aiming at audience right now? lock far. if not, lock audience
        else lockedHive = hive == audienceHive ? farHive : audienceHive;
    }

    // create + dpad. moves the spot we aim at
    // 0.5 in each press
    public void moveHive(double x, double y) {
        // dont let it go off the field
        if (!HiveCoords.onField(hive[0] + x) || !HiveCoords.onField(hive[1] + y)) return;
        hive[0] += x;
        hive[1] += y;
        hiveMoved = true;
    }

    // create + triangle. back to the Constants numbers
    public void resetHive() {
        // normal = the number you typed in Constants for this hive
        double[] normal = hive == audienceHive ? audienceNormal : farNormal;
        hive[0] = normal[0];
        hive[1] = normal[1];
        hiveMoved = true;
    }

    // saves both spots to the file
    public boolean saveHives() {
        // nothing changed
        if (!hiveMoved) return false;
        hiveMoved = false;
        // && saved = only true if both of them saved
        boolean saved = HiveCoords.save(color + "_audience", audienceHive, audienceNormal);
        saved = HiveCoords.save(color + "_far", farHive, farNormal) && saved;
        saveProblem = saved ? "" : "  COULDNT SAVE, write it down";
        return saved;
    }

    // text for the screen. also shows the Constants numbers if they are different
    public String hiveCoords() {
        double[] normal = hive == audienceHive ? audienceNormal : farNormal;
        boolean same = hive[0] == normal[0] && hive[1] == normal[1];
        // only adds the Constants part if you moved it
        return String.format("x %.2f  y %.2f%s%s", hive[0], hive[1],
                same ? "" : String.format("  (Constants: %.2f, %.2f)", normal[0], normal[1]), saveProblem);
    }

    // THE SHOOTING PART. call every loop
    // held = R2, force = L1, last one = indexer power when we arent shooting
    // every loop we ask: is anyone shooting, which gates can open, should balls move
    public void fire(boolean held, boolean force, double indexerWhenNotFiring) {
        long now = System.nanoTime();
        // time since the last loop
        double seconds = lastNs == 0 ? 0 : (now - lastNs) / 1e9;
        lastNs = now;

        // nobody is shooting. close the gates, timers to 0, indexer does what the intake wants
        // not holding R2 and not holding L1
        if (!held && !force) {
            for (ShooterSubsystem s : shooters) if (s.isOpen()) s.closeGate();
            // sets all 4 timers to 0 in one line
            heldSec = openSec = slowSec = firedSec = 0;
            indexer.setPower(indexerWhenNotFiring);
            // done, skip everything below
            return;
        }

        // count how long fire was held
        // += adds to it. so this is how long in total
        heldSec += seconds;

        // decide for each shooter if its gate should be open
        for (ShooterSubsystem s : shooters) {
            // L1 = always. R2 = has to be aimed, and one of these: already open, at speed,
            // or we waited too long and its close enough
            // already open stays open, because every ball slows the wheel for a moment
            boolean go = force || (s.isAimed()
                    && (s.isOpen() || s.atSpeed() || (heldSec > Constants.SPEED_WAIT_SEC && s.almostAtSpeed())));
            // ready and still closed, so open it and start the gate timer
            // only happens once, when it changes from closed to open
            if (go && !s.isOpen()) {
                s.openGate();
                openSec = 0;
            } else if (!go && s.isOpen()) {
                // not ready anymore, close it
                s.closeGate();
            }
        }

        // both closed = dont push any balls
        // nothing is ready yet, so wait here. next loop it checks again
        if (!pollen.isOpen() && !nectar.isOpen()) {
            openSec = 0;
            indexer.stop();
            return;
        }

        // how long a gate has been open
        openSec += seconds;

        // true if every open shooter is at speed
        // starts true, and any slow shooter makes it false
        boolean fast = true;
        for (ShooterSubsystem s : shooters) if (s.isOpen() && !s.atSpeed()) fast = false;
        // how long the speed has been low. each ball slows the wheel down
        // fast? back to 0. if not, keep counting
        slowSec = fast ? 0 : slowSec + seconds;

        // push balls if the gate had time to open, and the speed is good (or we waited enough)
        // GATE_OPEN_SEC = the gate needs a moment to swing out of the way first
        // FEED_PAUSE_SEC = dont wait forever for the speed, push anyway
        boolean feed = openSec >= Constants.GATE_OPEN_SEC && (force || fast || slowSec > Constants.FEED_PAUSE_SEC);
        // run or stop the indexer
        indexer.setPower(feed ? Constants.INDEXER_FIRE_POWER : 0);
        // count how long we really pushed balls. 2 seconds = the ball count resets
        if (feed) firedSec += seconds;
    }

    // teleop and auto check this
    // resets to 0 when they let go of fire
    public double getFiredSec() {
        return firedSec;
    }

    // auto uses this
    public void setFlywheels(boolean on) {
        flywheelsOn = on;
    }

    // triangle
    public void toggleFlywheels() {
        flywheelsOn = !flywheelsOn;
    }

    // dpad up and down
    // adds up. 2 presses up = 100 rpm more, until the program restarts
    public void trim(double rpm) {
        trimRpm += rpm;
    }

    // dpad left and right
    // + = left, - = right, 2 degrees each press
    public void nudge(double deg) {
        nudgeDeg += deg;
    }

    // everything from here down is words for the screen
    public String pollenStatus() {
        return pollen.status();
    }

    // the nectar line
    public String nectarStatus() {
        return nectar.status();
    }

    // which hive, and did player 2 pick it or is it just the closest
    public String hiveStatus() {
        return (hive == audienceHive ? "AUDIENCE" : "FAR") + (lockedHive == null ? " (closest)" : " (swapped)");
    }

    // what player 2 added with the dpad
    public String trimStatus() {
        // %+ shows the plus sign too, like +50
        return String.format("rpm %+.0f  turret %+.0f", trimRpm, nudgeDeg);
    }

    // false = indexer motor missing from the config
    public boolean isIndexerConnected() {
        return indexer.isConnected();
    }

    // everything off
    public void stop() {
        for (ShooterSubsystem s : shooters) s.stop();
        indexer.stop();
    }
}
