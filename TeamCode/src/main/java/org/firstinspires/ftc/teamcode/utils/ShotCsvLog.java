package org.firstinspires.ftc.teamcode.utils;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Locale;

// one row per ball shot, for the field test plan in tools/ftc_shooter_sim README 7b
// adds rows to the end, never rewrites old ones. pull it off the hub and feed it back to the sim
public class ShotCsvLog {

    public static final String HEADER = "time_s,lut_mode,distance_in,distance_source,target_rpm,"
            + "rpm_at_release,motor1_rpm_at_release,motor2_rpm_at_release,min_rpm_after_release,dip_pct,"
            + "hood_pos,battery_v,forced,scored";

    // everything about one shot
    public static class Shot {
        public double timeSec;
        public String lutMode = "";
        public double distanceIn;
        public boolean pedroDistance; // false = tape measure (manual)
        public double targetRpm;
        public double rpmAtRelease;   // average of both motors when the transfer started pushing the ball
        public double motor1Rpm;
        public double motor2Rpm;
        public double minRpm = Double.NaN; // lowest average rpm while that ball went through
        public double hoodPos = Double.NaN;
        public double batteryV = Double.NaN;
        public boolean forced;        // fired without waiting for isReadyToFire
        public boolean scored;

        // how far the wheel dropped below the target, in % of the target
        public double dipPct() {
            if (targetRpm <= 0 || Double.isNaN(minRpm)) return Double.NaN;
            return (targetRpm - minRpm) / targetRpm * 100.0;
        }
    }

    private final File file;
    private int saved = 0;

    public ShotCsvLog(File file) {
        this.file = file;
    }

    public File getFile() {
        return file;
    }

    // rows saved since this opmode started
    public int getSavedCount() {
        return saved;
    }

    // false = it didnt save
    public boolean append(Shot shot) {
        boolean newFile = !file.exists() || file.length() == 0;
        try (FileOutputStream bytes = new FileOutputStream(file, true); PrintWriter out = new PrintWriter(bytes)) {
            if (newFile) out.println(HEADER);
            out.println(row(shot));
            out.flush();
            if (out.checkError()) return false;
            // make sure its really on the disk in case the robot gets turned off
            bytes.getFD().sync();
        } catch (IOException e) {
            return false;
        }
        saved++;
        return true;
    }

    public static String row(Shot s) {
        return String.format(Locale.US, "%.1f,%s,%.1f,%s,%.0f,%.0f,%.0f,%.0f,%s,%s,%s,%s,%d,%d",
                s.timeSec, s.lutMode, s.distanceIn, s.pedroDistance ? "pedro" : "manual", s.targetRpm,
                s.rpmAtRelease, s.motor1Rpm, s.motor2Rpm,
                number(s.minRpm, "%.0f"), number(s.dipPct(), "%.2f"),
                number(s.hoodPos, "%.3f"), number(s.batteryV, "%.2f"),
                s.forced ? 1 : 0, s.scored ? 1 : 0);
    }

    private static String number(double value, String format) {
        return Double.isNaN(value) ? "" : String.format(Locale.US, format, value);
    }
}
