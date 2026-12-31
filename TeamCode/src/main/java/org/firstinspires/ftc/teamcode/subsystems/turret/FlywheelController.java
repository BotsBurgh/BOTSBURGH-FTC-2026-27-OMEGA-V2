
package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class FlywheelController {

    private double filtered = 0;
    private boolean initialized = false;

    public double calculate(double velocity, double target, double voltage) {

        if (target <= 0) {
            filtered = 0;
            initialized = false;
            return 0;
        }

        //init filter with actual velocituy
        if (!initialized) {
            filtered = velocity;
            initialized = true;
        }

        // smoothen
        filtered = ShooterConfig.filterAlpha * velocity
                + (1 - ShooterConfig.filterAlpha) * filtered;

        // calculate e
        double error = target - filtered;

        // PF correction
        double power = ShooterConfig.kS
                + ShooterConfig.kV * target
                + ShooterConfig.kP * error;

        // Voltage compensation
        if (ShooterConfig.voltageComp) {
            power *= ShooterConfig.nominalVoltage
                    / Math.max(voltage, 9.0);
        }

        // clamp
        return Math.max(0.0, Math.min(1.0, power));
    }
}
