package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ShooterConfig {
    public static double IDLE_VELOCITY = 0;
    public static boolean idleSameAsShoot = false;   // if true, leave as is
    public static double MIN_VELOCITY = 0;
    public static double MAX_VELOCITY = 1300;
    public static double kP = 0.0052;
    public static double kS = 0.16;               // static friction
    public static double kV = 0.000366;             // power per ticks
    public static double spinUpThreshold = 150;    // bang bang threshold
    public static double overspeedTolerance = 40; //bang bang threshold for coasting
    public static double filterAlpha = 0.4;       // 1 is no smoothing
    public static double velocityTolerance = 5;
    public static double manualHood = 0.3;
    public static double stableMs = 100;

    public static boolean manualMode = true;        // manual
    public static double manualVelocity = 1100;

    public static boolean voltageComp = true;
    public static double nominalVoltage = 13.0;   // voltage compensation was tuned

    // sorted by distance
    public static double[] tableD = {40, 55, 70, 85, 100, 120};
    public static double[] tableV = {1000, 1060, 1120, 1180, 1240, 1300};  //flywheelticks
    public static double[] tableH = {0.20, 0.25, 0.30, 0.35, 0.40, 0.45};   //hood pos

    public static double velocityFor(double d) { return lerp(tableD, tableV, d); }
    public static double hoodFor(double d)     { return lerp(tableD, tableH, d); }

    //idle target
    public static double idleVelocityFor(double shootVelocity) {
        return idleSameAsShoot ? shootVelocity : IDLE_VELOCITY;
    }
    //linear interpolation
    private static double lerp(double[] xs, double[] ys, double x) {
        int n = Math.min(xs.length, ys.length);
        if (n == 0) return 0;
        if (x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n -1];

        for (int i = 0; i < n - 1; i++) {
            if (x <= xs[i + 1]) {
                double span = xs[i + 1] - xs[i];
                if (span < 1e-9) return ys[i + 1];
                double t = (x - xs[i]) / span;
                return ys[i] + t * (ys[i + 1] - ys[i]);
            }
        }
        return ys[n - 1];
    }
}