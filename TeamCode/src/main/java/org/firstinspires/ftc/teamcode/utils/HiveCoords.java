package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Properties;

// saves the hive spots in a file on the robot, so they stay after a restart
public class HiveCoords {
    // only the laptop tests use this
    public static File testFile = null;

    // the file is hive_coords.txt in the FIRST folder
    // you can find it on the control hub at /sdcard/FIRST/hive_coords.txt
    private static File file() {
        return testFile != null ? testFile : new File(AppUtil.FIRST_FOLDER, "hive_coords.txt");
    }

    // opens the file. Properties = a list of names and values
    // looks like this inside: red_audience=58.0,56.15
    private static Properties read() {
        Properties all = new Properties();
        File file = file();
        // no file yet = empty list
        if (!file.exists()) return all;
        // try = this might fail. if it does, go to catch and dont crash
        try (FileReader in = new FileReader(file)) {
            all.load(in);
        } catch (IOException | IllegalArgumentException e) {
            // catch runs only if something went wrong
            // file is broken, act like its empty
            all.clear();
        }
        return all;
    }

    // gets one hive spot. normal = the one from Constants
    // name is like red_audience
    public static double[] load(String name, double[] normal) {
        // looks like 61.0,56.15
        String line = read().getProperty(name);
        // nothing saved, use Constants. clone = a copy so Constants never changes
        if (line == null) return normal.clone();
        try {
            // cut it at the comma into x and y
            // parts[0] is x, parts[1] is y
            String[] parts = line.split(",");
            // text into numbers
            double x = Double.parseDouble(parts[0]);
            double y = Double.parseDouble(parts[1]);
            // only use it if its really on the field
            if (onField(x) && onField(y)) return new double[]{x, y};
        } catch (RuntimeException e) {
            // it wasnt a number, use Constants
            return normal.clone();
        }
        return normal.clone();
    }

    // saves one hive spot. true = it worked
    // the other spots in the file stay the same
    public static boolean save(String name, double[] spot, double[] normal) {
        Properties all = read();
        // same as Constants, so no need to save it
        if (spot[0] == normal[0] && spot[1] == normal[1]) all.remove(name);
        else all.setProperty(name, spot[0] + "," + spot[1]);

        // write a new file first, then swap. if the battery dies in the middle the old one is ok
        // temp = a new file next to the old one
        File temp = new File(file().getPath() + ".new");
        try (FileWriter out = new FileWriter(temp)) {
            all.store(out, null);
        } catch (IOException e) {
            // false = couldnt save, and the screen says so
            return false;
        }
        // the new file takes the old ones place
        return temp.renameTo(file());
    }

    // from 0 to the size of the field
    // stops a bad number from aiming at nothing
    public static boolean onField(double number) {
        return number >= 0 && number <= Constants.FIELD_SIZE_IN;
    }
}
