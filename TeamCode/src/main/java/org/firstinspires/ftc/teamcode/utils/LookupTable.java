package org.firstinspires.ftc.teamcode.utils;

// a cheat sheet of distance -> value that worked
// figures out the in between distances by itself
public class LookupTable {

    // double[] = a list of numbers. both lists line up, row 1 with row 1
    // example: {35, 40} and {3185, 3060} means 35 in = 3185 rpm
    private final double[] distances;
    private final double[] values;

    // distances have to go smallest to biggest
    // runs when you make a new table
    public LookupTable(double[] distances, double[] values) {
        // crash right away if the table is set up wrong, not mid match
        // length = how many numbers are in the list
        if (distances.length != values.length) {
            throw new IllegalArgumentException("distances and values need the same number of rows");
        }
        if (distances.length < 2) {
            throw new IllegalArgumentException("need at least 2 rows");
        }
        // i goes 1, 2, 3 and so on, and checks each number against the one before it
        // lists start counting at 0, so [0] is the first number
        for (int i = 1; i < distances.length; i++) {
            if (distances[i] <= distances[i - 1]) {
                throw new IllegalArgumentException("distances have to go smallest to biggest");
            }
        }

        // copies so nobody can change the table after
        // this.distances is the one up top, distances is the one we were given
        this.distances = distances.clone();
        this.values = values.clone();
    }

    // true if this distance is inside the table
    // outside it we dont trust the shot
    public boolean inRange(double distance) {
        // length - 1 is the last one, because we count from 0
        return distance >= distances[0] && distance <= distances[distances.length - 1];
    }

    // true if its closer than the first row
    public boolean tooClose(double distance) {
        return distance < distances[0];
    }

    // gets the value for this distance
    // example: 42.5 in is halfway between 40 and 45, so it gives the rpm halfway between
    public double get(double distance) {
        // closer than the first row, use the first row
        if (distance <= distances[0]) return values[0];

        // farther than the last row, use the last row
        int last = distances.length - 1;
        if (distance >= distances[last]) return values[last];

        // find the first row thats farther than us
        int i = 1;
        // while = keep doing it. i++ = go to the next row
        while (distances[i] < distance) i++;

        // how far we are between the two rows, 0 to 1
        // example: 42.5 is 2.5 past 40, and the rows are 5 apart, so t = 0.5
        double t = (distance - distances[i - 1]) / (distances[i] - distances[i - 1]);

        // go that far between the two values
        // start at the row before us and add part of the jump to the next row
        return values[i - 1] + t * (values[i] - values[i - 1]);
    }
}
