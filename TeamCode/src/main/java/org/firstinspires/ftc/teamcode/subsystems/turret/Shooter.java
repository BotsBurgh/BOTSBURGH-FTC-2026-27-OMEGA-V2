package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class Shooter {
    private final DcMotorEx[] motors;      // both flywheel motors, always commanded together
    private final DcMotorEx lead;          // velocity is read from this one
    private final VoltageSensor battery;

    private boolean enabled = false;
    private double requested = 0;          // what the calculator asked for
    private double trim = 0;               // per-shot offset (autos use this)
    public double velocityOffset = 0;      // live offset
    private double target = 0;             // what the motors are actually commanded
    private long inBandSinceNs = 0;

    private double voltage = 12.0;
    private long lastVoltageNs = 0;
    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;

    public Shooter(HardwareMap hw) {
        lead = hw.get(DcMotorEx.class, "shooterL");
        DcMotorEx right = hw.get(DcMotorEx.class, "shooterR");
        motors = new DcMotorEx[]{lead, right};
        // If the two motors face opposite ways, reverse one: right.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotorEx m : motors) {
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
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

        if (Math.abs(t - target) > 2) {      // only send when the target actually changed
            target = t;
            for (DcMotorEx m : motors) m.setVelocity(t);
        }

        boolean inBand = enabled && target > 0 && isUpToSpeed();
        if (!inBand) inBandSinceNs = 0;
        else if (inBandSinceNs == 0) inBandSinceNs = System.nanoTime();
    }

    public void halt() {
        enabled = false;
        target = 0;
        inBandSinceNs = 0;
        for (DcMotorEx m : motors) {
            m.setVelocity(0);
            m.setPower(0);
        }
    }

    /** writes pidf to the motors, only pushes if something changed **/
    private void applyPidf() {
        long now = System.nanoTime();
        if (now - lastVoltageNs > 250_000_000L) {      // read the battery 4x/sec, not every loop
            lastVoltageNs = now;
            voltage = battery.getVoltage();
        }

        double kf = ShooterConfig.kF;
        if (ShooterConfig.voltageComp) {
            kf *= ShooterConfig.nominalVoltage / Math.max(voltage, 9.0);
        }

        boolean changed = ShooterConfig.kP != appliedP || ShooterConfig.kI != appliedI
                || ShooterConfig.kD != appliedD || Math.abs(kf - appliedF) > 0.05;
        if (!changed) return;

        appliedP = ShooterConfig.kP; appliedI = ShooterConfig.kI;
        appliedD = ShooterConfig.kD; appliedF = kf;
        PIDFCoefficients pidf = new PIDFCoefficients(appliedP, appliedI, appliedD, appliedF);
        for (DcMotorEx m : motors) m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    // ---------------- Status ----------------

    public double getShooterVel() { return lead.getVelocity(); }
    public double getTargetVel() { return target; }
    public double getVoltage() { return voltage; }

    public boolean isUpToSpeed() {
        return target > 0 && Math.abs(target - getShooterVel()) <= ShooterConfig.velocityTolerance;
    }
    public boolean isStable(double ms) {
        return inBandSinceNs != 0 && (System.nanoTime() - inBandSinceNs) > ms * 1e6;
    }
    public boolean atTargetVelocity() { return isStable(ShooterConfig.stableMs); }
}