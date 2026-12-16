package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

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

    public Shooter(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, "shooter");
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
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
        if (ShooterConfig.kP != appliedP || ShooterConfig.kI != appliedI
                || ShooterConfig.kD != appliedD || ShooterConfig.kF != appliedF) {
            appliedP = ShooterConfig.kP; appliedI = ShooterConfig.kI;
            appliedD = ShooterConfig.kD; appliedF = ShooterConfig.kF;
            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(appliedP, appliedI, appliedD, appliedF));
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