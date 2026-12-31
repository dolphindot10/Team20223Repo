package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Properties;

public class HiveCoords {
    public static File testFile = null;

    private static File file() {
        return testFile != null ? testFile : new File(AppUtil.FIRST_FOLDER, "hive_coords.txt");
    }

    private static Properties read() {
        Properties all = new Properties();
        File file = file();
        if (!file.exists()) return all;
        try (FileReader in = new FileReader(file)) {
            all.load(in);
        } catch (IOException | IllegalArgumentException e) {
            all.clear();
        }
        return all;
    }

    public static double[] load(String name, double[] normal) {
        String line = read().getProperty(name);
        if (line == null) return normal.clone();
        try {
            String[] parts = line.split(",");
            double x = Double.parseDouble(parts[0]);
            double y = Double.parseDouble(parts[1]);
            if (onField(x) && onField(y)) return new double[]{x, y};
        } catch (RuntimeException e) {
            return normal.clone();
        }
        return normal.clone();
    }

    public static boolean save(String name, double[] spot, double[] normal) {
        Properties all = read();
        if (spot[0] == normal[0] && spot[1] == normal[1]) all.remove(name);
        else all.setProperty(name, spot[0] + "," + spot[1]);

        File temp = new File(file().getPath() + ".new");
        try (FileWriter out = new FileWriter(temp)) {
            all.store(out, null);
        } catch (IOException e) {
            return false;
        }
        return temp.renameTo(file());
    }

    public static boolean onField(double number) {
        return number >= 0 && number <= Constants.FIELD_SIZE_IN;
    }
}
