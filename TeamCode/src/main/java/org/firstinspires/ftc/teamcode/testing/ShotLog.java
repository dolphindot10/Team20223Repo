package org.firstinspires.ftc.teamcode.testing;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Locale;
import java.util.TreeMap;

// saves the shots that worked to a file on the hub, so they survive a restart
// one row per ball and spot. saving again replaces the old row
public class ShotLog {

    private static final String HEADER = "ball,spot,distance_in,rpm,hood,mover,battery_v";

    private final File file;
    private TreeMap<String, String> rows = new TreeMap<>();
    private boolean canRead = true;

    public ShotLog(File file) {
        this.file = file;
        if (!file.exists()) return;
        try (BufferedReader in = new BufferedReader(new FileReader(file))) {
            String line;
            while ((line = in.readLine()) != null) {
                // skip the header and anything broken
                String[] p = line.split(",");
                if (p.length != 6 && p.length != 7) continue;
                // old rows dont have the battery
                if (p.length == 6) line += ",none";
                if (p[0].equals("pollen") || p[0].equals("nectar")) rows.put(p[0] + p[1], line);
            }
        } catch (IOException e) {
            // cant read it, so dont save over it
            canRead = false;
        }
    }

    // false = it didnt save
    public boolean save(boolean nectar, int spot, double distance, double rpm, double hood, double mover, double volts) {
        if (!canRead) return false;
        String row = String.format(Locale.US, "%s,%s,%.1f,%.0f,%s,%s,%s",
                ball(nectar), letter(spot), distance, rpm, number(hood, "%.3f"), number(mover, "%.3f"), number(volts, "%.1f"));
        TreeMap<String, String> updated = new TreeMap<>(rows);
        updated.put(ball(nectar) + letter(spot), row);

        // write a new file then swap it in, so losing power cant wipe the old one
        File temp = new File(file.getPath() + ".tmp");
        try (FileOutputStream bytes = new FileOutputStream(temp); PrintWriter out = new PrintWriter(bytes)) {
            out.println(HEADER);
            for (String r : updated.values()) out.println(r);
            if (out.checkError()) return false;
            bytes.getFD().sync();
        } catch (IOException e) {
            return false;
        }
        if (!temp.renameTo(file)) return false;
        rows = updated;
        return true;
    }

    // null = nothing saved there yet
    public String get(boolean nectar, int spot) {
        return rows.get(ball(nectar) + letter(spot));
    }

    // 0 = A, 1 = B ...
    public static String letter(int spot) {
        return String.valueOf((char) ('A' + spot));
    }

    private static String ball(boolean nectar) {
        return nectar ? "nectar" : "pollen";
    }

    private static String number(double value, String format) {
        return Double.isNaN(value) ? "none" : String.format(Locale.US, format, value);
    }
}
