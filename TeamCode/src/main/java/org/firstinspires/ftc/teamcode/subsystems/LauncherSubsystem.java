package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class LauncherSubsystem {
    private final ShooterSubsystem pollen = ShooterSubsystem.pollen();
    private final ShooterSubsystem nectar = ShooterSubsystem.nectar();
    private final ShooterSubsystem[] shooters = {pollen, nectar};
    private final IndexerSubsystem indexer = new IndexerSubsystem();

    private final double[] audienceHive, farHive;

    private double[] lockedHive = null;
    private double[] hive;

    private boolean flywheelsOn = false;
    private double trimRpm = 0;
    private double nudgeDeg = 0;

    private double heldSec = 0;
    private double openSec = 0;
    private double slowSec = 0;
    private double firedSec = 0;
    private long lastNs = 0;

    public LauncherSubsystem(boolean isRed) {
        audienceHive = isRed ? Constants.RED_AUDIENCE_HIVE : Constants.BLUE_AUDIENCE_HIVE;
        farHive = isRed ? Constants.RED_FAR_HIVE : Constants.BLUE_FAR_HIVE;
        hive = audienceHive;
    }

    public void init(HardwareMap hwMap) {
        for (ShooterSubsystem s : shooters) s.init(hwMap);
        indexer.init(hwMap);
    }

    public void closeGates() {
        for (ShooterSubsystem s : shooters) s.closeGate();
    }

    public void aim(Pose pose) {
        if (lockedHive != null) hive = lockedHive;
        else if (pose != null) hive = closest(pose);

        for (ShooterSubsystem s : shooters) s.update(pose, hive, flywheelsOn, trimRpm, nudgeDeg);
    }

    private double[] closest(Pose pose) {
        double audience = Math.hypot(audienceHive[0] - pose.x(), audienceHive[1] - pose.y());
        double far = Math.hypot(farHive[0] - pose.x(), farHive[1] - pose.y());
        return audience <= far ? audienceHive : farHive;
    }

    public void swapHive() {
        if (lockedHive != null) lockedHive = null;
        else lockedHive = hive == audienceHive ? farHive : audienceHive;
    }

    public void fire(boolean held, boolean force, double indexerWhenNotFiring) {
        long now = System.nanoTime();
        double seconds = lastNs == 0 ? 0 : (now - lastNs) / 1e9;
        lastNs = now;

        if (!held && !force) {
            for (ShooterSubsystem s : shooters) if (s.isOpen()) s.closeGate();
            heldSec = openSec = slowSec = firedSec = 0;
            indexer.setPower(indexerWhenNotFiring);
            return;
        }

        heldSec += seconds;

        for (ShooterSubsystem s : shooters) {
            boolean go = force || (s.isAimed()
                    && (s.isOpen() || s.atSpeed() || (heldSec > Constants.SPEED_WAIT_SEC && s.almostAtSpeed())));
            if (go && !s.isOpen()) {
                s.openGate();
                openSec = 0;
            } else if (!go && s.isOpen()) {
                s.closeGate();
            }
        }

        if (!pollen.isOpen() && !nectar.isOpen()) {
            openSec = 0;
            indexer.stop();
            return;
        }

        openSec += seconds;

        boolean fast = true;
        for (ShooterSubsystem s : shooters) if (s.isOpen() && !s.atSpeed()) fast = false;
        slowSec = fast ? 0 : slowSec + seconds;

        boolean feed = openSec >= Constants.GATE_OPEN_SEC && (force || fast || slowSec > Constants.FEED_PAUSE_SEC);
        indexer.setPower(feed ? Constants.INDEXER_FIRE_POWER : 0);
        if (feed) firedSec += seconds;
    }

    public double getFiredSec() {
        return firedSec;
    }

    public void setFlywheels(boolean on) {
        flywheelsOn = on;
    }

    public void toggleFlywheels() {
        flywheelsOn = !flywheelsOn;
    }

    public void trim(double rpm) {
        trimRpm += rpm;
    }

    public void nudge(double deg) {
        nudgeDeg += deg;
    }

    public String pollenStatus() {
        return pollen.status();
    }

    public String nectarStatus() {
        return nectar.status();
    }

    public String hiveStatus() {
        return (hive == audienceHive ? "AUDIENCE" : "FAR") + (lockedHive == null ? " (closest)" : " (swapped)");
    }

    public String trimStatus() {
        return String.format("rpm %+.0f  turret %+.0f", trimRpm, nudgeDeg);
    }

    public boolean isIndexerConnected() {
        return indexer.isConnected();
    }

    public void stop() {
        for (ShooterSubsystem s : shooters) s.stop();
        indexer.stop();
    }
}
