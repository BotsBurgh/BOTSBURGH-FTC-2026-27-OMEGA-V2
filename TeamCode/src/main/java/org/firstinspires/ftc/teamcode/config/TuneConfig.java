package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TuneConfig {
    // Flywheel step test
    public static double stepLow = 700, stepHigh = 1100, stepPeriodS = 3.0;
    // Turret step test (done by stepping the aim trim)
    public static double turretStepDeg = 10;
    // Ticks calibration
    public static double calDegrees = 180;      // angle you turn between mark A and mark B
    public static double calServoPower = 0.15;  // gamepad2 left stick drives the turret at this max power
}