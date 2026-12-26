package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;

@TeleOp(name = "Shooter Flywheel Tuner", group = "tune")
public class TurretTune extends OpMode {

    private Shooter shooter;
    private DcMotorEx lead;
    private VoltageSensor battery;

    private boolean flywheelOn = false;
    private double filteredVel = 0.0;
    private double minVel = 0.0;
    private double maxVel = 0.0;

    private boolean lastA, lastX;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        lead = hardwareMap.get(DcMotorEx.class, "shooterL");
        battery = hardwareMap.voltageSensor.iterator().next();

        ShooterConfig.manualMode = true;
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Ready. Tune kS -> kV -> kP in Panels.");
        telemetry.addLine("[A] Toggle Flywheel | [X] Reset Min/Max");
        telemetry.update();
    }

    @Override
    public void loop() {
        // --- Only needed controls: [A] toggle, [X] reset min/max ---
        boolean a = gamepad1.a && !lastA;
        boolean x = gamepad1.x && !lastX;
        lastA = gamepad1.a;
        lastX = gamepad1.x;

        if (a) {
            flywheelOn = !flywheelOn;
            resetMinMax();
        }
        if (x) {
            resetMinMax();
        }

        // --- Run real Shooter controller using live Panels values ---
        shooter.setTarget(ShooterConfig.manualVelocity);
        shooter.setEnabled(flywheelOn);
        shooter.update();

        // --- Live readings ---
        double rawVel = lead.getVelocity();
        filteredVel = ShooterConfig.filterAlpha * rawVel + (1 - ShooterConfig.filterAlpha) * filteredVel;
        double voltage = Math.max(battery.getVoltage(), 9.0);
        double error = ShooterConfig.manualVelocity - filteredVel;

        if (flywheelOn && filteredVel > 200) {
            if (minVel == 0 || filteredVel < minVel) minVel = filteredVel;
            if (filteredVel > maxVel) maxVel = filteredVel;
        }

        // --- Driver Station Telemetry ---
        telemetry.addLine("=== SHOOTER FLYWHEEL TUNER ===");
        telemetry.addData("Flywheel [A]", flywheelOn ? "ON" : "OFF");
        telemetry.addData("Target / Actual Vel", "%.0f / %.0f ticks/s",
                ShooterConfig.manualVelocity, filteredVel);
        telemetry.addData("Error", "%.1f ticks/s", error);
        telemetry.addData("Min / Max [X reset]", "%.0f / %.0f", minVel, maxVel);
        telemetry.addData("At Target Velocity", shooter.atTargetVelocity());
        telemetry.addData("Battery Voltage", "%.2f V (comp %s)",
                voltage, ShooterConfig.voltageComp ? "ON" : "OFF");
        telemetry.addLine("");

        telemetry.addLine("--- LIVE PANELS VALUES ---");
        telemetry.addData("kS | kV | kP", "%.4f | %.6f | %.5f",
                ShooterConfig.kS, ShooterConfig.kV, ShooterConfig.kP);
        telemetry.addLine("");

        // --- Guided instructions based on current Panels values ---
        telemetry.addLine("--- WHAT TO DO NEXT ---");
        if (ShooterConfig.kS <= 0) {
            telemetry.addLine("1. Set kV=0, kP=0. Raise kS until wheels JUST spin.");
        } else if (ShooterConfig.kV <= 0) {
            double voltScale = ShooterConfig.voltageComp
                    ? (ShooterConfig.nominalVoltage / voltage) : 1.0;
            if (flywheelOn && filteredVel > 100) {
                double powerApprox = ShooterConfig.kS + 0;
                telemetry.addLine("2. Spin-up active. Increase kV in Panels until");
                telemetry.addLine("   steady vel matches target without kP.");
                telemetry.addData("   Approx kV (1/maxVel)", "%.6f", (1.0 / voltScale) / filteredVel);
            } else {
                telemetry.addLine("2. Turn flywheel ON [A]. Start raising kV in Panels");
                telemetry.addLine("   until Error hovers near 0 (leave kP = 0).");
            }
        } else if (ShooterConfig.kP <= 0) {
            telemetry.addLine("3. Raise kP in Panels until velocity recovers fast");
            telemetry.addLine("   after feeding a ball, without oscillating.");
        } else {
            telemetry.addLine("4. Feed balls & press [X] to check Min/Max drop.");
            telemetry.addLine("   Fine-tune kV (steady error) and kP (recovery).");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.halt();
    }

    private void resetMinMax() {
        minVel = 0.0;
        maxVel = 0.0;
    }
}