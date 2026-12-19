package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class Shooter {
    private final DcMotorEx motor;

    private boolean enabled = false;
    private double requested = 0;          // what the calculator asked for
    private double trim = 0;               // per-shot offset (autos use this)
    public double velocityOffset = 0;      // live offset (TeleVELOCITY uses this)
    private double target = 0;             // what the motor is actually commanded
    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;
    private long inBandSinceNs = 0;

    private final VoltageSensor battery;       // set in the constructor, see below
    private double voltage = 12.0;
    private long lastVoltageNs = 0;
    private double lastKf = -1;


    public Shooter(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, "shooter");
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        battery = hw.voltageSensor.iterator().next();
        applyPidf();
    }

    // ---------------- Commands ----------------

    public void setTarget(double ticksPerSec) { requested = ticksPerSec; }

    public void setEnabled(boolean on) {
        if (on && !enabled) { target = 0; inBandSinceNs = 0; }   // not "at speed" until update() applies it
        enabled = on;
    }
    public boolean isEnabled() { return enabled; }

    public void adjustTrim(double d) { trim += d; }
    public void setTrim(double t) { trim = t; }
    public void resetTrim() { trim = 0; }
    public double getTrim() { return trim; }

    // ---------------- Loop ----------------

    public void update() {
        applyPidf();

        double shoot = requested + trim + velocityOffset;
        double t = enabled ? shoot : ShooterConfig.idleVelocityFor(shoot);
        if (t > 0) t = Math.max(ShooterConfig.MIN_VELOCITY, Math.min(ShooterConfig.MAX_VELOCITY, t));

        if (Math.abs(t - target) > 2) {
            target = t;
            motor.setVelocity(t);
        }

        boolean inBand = enabled && target > 0
                && Math.abs(target - motor.getVelocity()) <= ShooterConfig.velocityTolerance;
        if (inBand) { if (inBandSinceNs == 0) inBandSinceNs = System.nanoTime(); }
        else inBandSinceNs = 0;
    }

    public void halt() {
        enabled = false;
        target = 0;
        inBandSinceNs = 0;
        motor.setVelocity(0);
        motor.setPower(0);
    }

    private void applyPidf() {
        // Read the battery 4x per second, not every loop
        long now = System.nanoTime();
        if (now - lastVoltageNs > 250_000_000L) {
            lastVoltageNs = now;
            voltage = battery.getVoltage();
        }
        // Scale kF by how far the battery is from the voltage you tuned at
        double kf = ShooterConfig.kF;
        if (ShooterConfig.voltageComp) {
            kf *= ShooterConfig.nominalVoltage / Math.max(voltage, 9.0);
        }
        // Only write to the hub when something changed
        if (ShooterConfig.kP != appliedP || ShooterConfig.kI != appliedI
                || ShooterConfig.kD != appliedD || Math.abs(kf - appliedF) > 0.05) {
            appliedP = ShooterConfig.kP; appliedI = ShooterConfig.kI;
            appliedD = ShooterConfig.kD; appliedF = kf;
            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(appliedP, appliedI, appliedD, appliedF));
        }
    }
    private void updateVoltageComp() {
        long now = System.nanoTime();
        if (now - lastVoltageNs < 250_000_000L) return;   // read the battery 4x/sec, not every loop
        lastVoltageNs = now;

        voltage = battery.getVoltage();

        double kf = ShooterConfig.kF;
        if (ShooterConfig.voltageComp) {
            kf = ShooterConfig.kF * ShooterConfig.nominalVoltage / Math.max(voltage, 9.0);
        }

        if (Math.abs(kf - lastKf) > 0.05) {               // only write to the hub when it changed
            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(ShooterConfig.kP, ShooterConfig.kI, ShooterConfig.kD, kf));
            lastKf = kf;
        }
    }


    // ---------------- Status ----------------

    public double getShooterVel() { return motor.getVelocity(); }
    public double getTargetVel() { return target; }

    public boolean isUpToSpeed() {
        return target > 0 && Math.abs(target - getShooterVel()) <= ShooterConfig.velocityTolerance;
    }
    public boolean isStable(double ms) {
        return inBandSinceNs != 0 && (System.nanoTime() - inBandSinceNs) > ms * 1e6;
    }
    public boolean atTargetVelocity() { return isStable(ShooterConfig.stableMs); }
}