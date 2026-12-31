package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/** PURE MATH, there is vel and heading in, and ShotSolution.java out */
@Configurable
public class ShotCalculator {

    //SOTM
    public static boolean sotmEnabled = false;
    public static double latencySec = 0.05;   // pose projected this far ahead
    public static double minSpeed = 2.0;      // in/s, below this treat as stationary
    public static double tofK = 11.7;         // time of flight = tofK * distance / flywheelTicks

    // -shooting range
    public static double minDist = 20, maxDist = 150;

    // -i dont think we really nee this
    public static boolean hoodCompEnabled = false;
    public static double hoodCompGain = 1.0;        // hood units removed per 100% speed loss
    public static double hoodCompDeadband = 0.01;   // ignore drops under 1%
    public static double hoodCompMaxLoss = 0.15;    // cap at 15% loss

    private static final double MAX_TRIM_RAD = Math.toRadians(10);

    private final ShotSolution sol = new ShotSolution();
    private double distOverride = Double.NaN;  //liemlight relocalizationif we want it
    private double driverTrimRad = 0;           // trimming

    //solve
    public ShotSolution solve(Pose p, double vx, double vy) {
        double[] z = TurretConfig.zone(p);          // {goalX, goalY, trimDeg, velTrim}
        double[] pv = TurretConfig.pivot(p);        //turret pivot position

       //turret point
        double dx = z[0] - pv[0], dy = z[1] - pv[1];
        double distance = Math.hypot(dx, dy);
        double aimAngle = Math.atan2(dy, dx);
        double effDist = distance;

        if (sotmEnabled && distance >= minDist && distance <= maxDist) {
            double[] lead = leadForMotion(pv[0], pv[1], z[0], z[1], vx, vy);
            aimAngle = lead[0];
            effDist = lead[1];
        }

        if (!Double.isNaN(distOverride)) effDist = distOverride;

        //relative angle
        double err = aimAngle - p.heading()
                - Math.toRadians(TurretConfig.shooterOffsetDeg + z[2]) + driverTrimRad;

        sol.distance = distance;
        sol.effDistance = effDist;
        sol.aimAngleRad = aimAngle;
        sol.aimErrorRad = Math.atan2(Math.sin(err), Math.cos(err));
        sol.flywheel = ShooterConfig.manualMode
                ? ShooterConfig.manualVelocity
                : ShooterConfig.velocityFor(effDist) + z[3];
        sol.hood = ShooterConfig.manualMode ? ShooterConfig.manualHood : ShooterConfig.hoodFor(effDist);
        sol.valid = distance >= minDist && distance <= maxDist;
        return sol;
    }

    /**
     * Shoot-on-the-move lead. Returns {aimAngleRad, effectiveDistance}.
     * Projects the pivot ahead by the latency, then aims off the line of sight
     * so the ball's velocity plus the robot's velocity lands on the goal.
     */
    private static double[] leadForMotion(double pivX, double pivY, double goalX, double goalY,
                                          double vx, double vy) {
        double px = pivX + vx * latencySec, py = pivY + vy * latencySec;
        double ddx = goalX - px, ddy = goalY - py;
        double x = Math.hypot(ddx, ddy);
        double line = Math.atan2(ddy, ddx);

        double speed = Math.hypot(vx, vy);
        double vToward = 0, vTan = 0;
        if (speed >= minSpeed) {
            double th = Math.atan2(vy, vx) - line;
            vToward = Math.cos(th) * speed;      // + = moving toward the goal
            vTan = Math.sin(th) * speed;         // + = moving left of the line of sight
        }

        double t = Math.max(0.05, tofK * x / Math.max(ShooterConfig.velocityFor(x), 300));
        double vxComp = Math.max(1, x / t - vToward);
        double xNew = Math.hypot(vxComp, vTan) * t;

        return new double[]{
                line - Math.atan2(vTan, vxComp),
                Math.max(minDist, Math.min(maxDist, xNew))
        };
    }


    // Hood compensation



    public static double compensateHood(double hood, double actualVel, double targetVel, boolean feeding) {
        if (!hoodCompEnabled || !feeding || targetVel < 1) return hood;

        double loss = 1.0 - actualVel / targetVel;   // 0 = on target, 0.1 = 10% slow
        if (loss < hoodCompDeadband) return hood;    // on target or above: no change
        loss = Math.min(loss, hoodCompMaxLoss);

        return Math.max(0.0, Math.min(1.0, hood - hoodCompGain * loss));
    }


    // getters and setters


    public void setDistanceOverride(double d) { distOverride = d; }
    public void clearDistanceOverride() { distOverride = Double.NaN; }

    public void adjustAimTrimDeg(double deg) {
        driverTrimRad = Math.max(-MAX_TRIM_RAD, Math.min(MAX_TRIM_RAD, driverTrimRad + Math.toRadians(deg)));
    }
    public void resetAimTrim() { driverTrimRad = 0; }
    public double getAimTrimDeg() { return Math.toDegrees(driverTrimRad); }
}