package org.firstinspires.ftc.teamcode.teleops;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

@Configurable
@TeleOp(name = "TurretTuner", group = "Tuning")
public class TurretTuner extends OpMode {

    public static double targetDeg = 0;     // change live in Panels
    public static boolean run = false;      // false = servos off
    public static boolean stepTest = false; // alternate between targetDeg and -targetDeg every stepSec
    public static double stepSec = 2.0;

    private Intake intake;
    private Turret turret;
    private long stepStartNs;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap, () -> intake.position());
        stepStartNs = System.nanoTime();
    }

    @Override
    public void loop() {
        double t = targetDeg;
        if (stepTest && ((System.nanoTime() - stepStartNs) / 1e9 / stepSec) % 2 >= 1) t = -targetDeg;

        if (run) turret.update(t, 0, true);
        else turret.stop();

        telemetry.addData("Target", "%.1f", turret.getTargetDeg());
        telemetry.addData("Angle", "%.1f", turret.getAngleDeg());
        telemetry.addData("Error", "%.2f", turret.getTargetDeg() - turret.getAngleDeg());
        telemetry.addData("Raw ticks", "%.0f", intake.position());
        telemetry.update();
    }

    @Override
    public void stop() { turret.stop(); }
}