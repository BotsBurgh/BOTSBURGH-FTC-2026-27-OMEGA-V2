package org.firstinspires.ftc.teamcode.config;

import java.util.Arrays;

/** Distance -> flywheel velocity / hood lookup. Add rows in any order. */
public final class ShotTable {

    // {distance (in), flywheel (ticks/s), hood}
    // Seeded from your old regression. Replace with measured values and add more rows.
    private static final double[][] ROWS = {
            {50,  1120, 0.5},
            {60,  1167, 0.5},
            {70,  1242, 0.5},
            {80,  1328, 0.5},
            {90,  1386, 0.5},
            {100, 1357, 0.5},
            {110, 1163, 0.5},
    };

    private static final double[][] T = ROWS.clone();
    static { Arrays.sort(T, (a, b) -> Double.compare(a[0], b[0])); }

    private ShotTable() {}

    public static double velocityFor(double dist) { return interp(dist, 1); }
    public static double hoodFor(double dist)     { return interp(dist, 2); }

    private static double interp(double d, int col) {
        int n = T.length;
        if (d <= T[0][0])     return T[0][col];        // clamp below first row
        if (d >= T[n - 1][0]) return T[n - 1][col];    // clamp above last row

        for (int i = 1; i < n; i++) {
            if (d <= T[i][0]) {
                double span = T[i][0] - T[i - 1][0];
                if (span < 1e-9) return T[i][col];     // duplicate distance guard
                double f = (d - T[i - 1][0]) / span;
                return T[i - 1][col] + f * (T[i][col] - T[i - 1][col]);
            }
        }
        return T[n - 1][col];
    }
}