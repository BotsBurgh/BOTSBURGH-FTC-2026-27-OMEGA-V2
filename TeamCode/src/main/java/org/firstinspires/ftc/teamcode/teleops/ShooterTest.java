
package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;

@TeleOp(name = "shootingthetestinger", group = "testerboiii")
public class ShooterTest extends LinearOpMode {

    private static final String HOOD_NAME = "hood";

    private static final double VELOCITY_STEP = 25;
    private static final double HOOD_STEP = 0.05;

    @Override
    public void runOpMode() {

        Shooter shooter = new Shooter(hardwareMap);
        Servo hood = hardwareMap.get(Servo.class, HOOD_NAME);
//         Intake intake = new Intake(hardwareMap);

        double hoodPosition = ShooterConfig.manualHood;

        boolean shooterOn = false;

        boolean lastX = false;
        boolean lastRB = false;
        boolean lastLB = false;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;

        shooter.setTarget(ShooterConfig.manualVelocity);
        hood.setPosition(hoodPosition);

        waitForStart();

        while (opModeIsActive()) {

            // Toggle shooter
            if (gamepad1.x && !lastX) {
                shooterOn = !shooterOn;
                shooter.setEnabled(shooterOn);
            }
            lastX = gamepad1.x;

            // Increase shooter velocity
            if (gamepad1.right_bumper && !lastRB) {
                ShooterConfig.manualVelocity += VELOCITY_STEP;
            }
            lastRB = gamepad1.right_bumper;

            // Decrease shooter velocity
            if (gamepad1.left_bumper && !lastLB) {
                ShooterConfig.manualVelocity -= VELOCITY_STEP;
            }
            lastLB = gamepad1.left_bumper;

            // Clamp velocity
            ShooterConfig.manualVelocity = Math.max(
                    ShooterConfig.MIN_VELOCITY,
                    Math.min(ShooterConfig.MAX_VELOCITY,
                            ShooterConfig.manualVelocity)
            );

            // Set target velocity
            shooter.setTarget(ShooterConfig.manualVelocity);

            // Increase hood position
            if (gamepad1.dpad_up && !lastDpadUp) {
                hoodPosition += HOOD_STEP;
            }
            lastDpadUp = gamepad1.dpad_up;

            // Decrease hood position
            if (gamepad1.dpad_down && !lastDpadDown) {
                hoodPosition -= HOOD_STEP;
            }
            lastDpadDown = gamepad1.dpad_down;

            // Clamp hood position
            hoodPosition = Math.max(0.0, Math.min(1.0, hoodPosition));

            // Apply hood position
            hood.setPosition(hoodPosition);
            ShooterConfig.manualHood = hoodPosition;

            // Update PID shooter
            shooter.update();

            telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
            telemetry.addData("Target Velocity", "%.1f",
                    shooter.getTargetVel());
            telemetry.addData("Actual Velocity", "%.1f",
                    shooter.getShooterVel());
            telemetry.addData("Motor Power", "%.2f",
                    shooter.getPower());
            telemetry.addData("Up To Speed", shooter.isUpToSpeed());

            telemetry.addData("Hood Position", "%.2f", hoodPosition);

            telemetry.addData("kP", ShooterConfig.kP);
            telemetry.addData("kS", ShooterConfig.kS);
            telemetry.addData("kV", ShooterConfig.kV);

            telemetry.addData("Controls",
                    "X: Toggle | RB/LB: Velocity");
            telemetry.addData("Controls",
                    "Dpad Up/Down: Hood");

            telemetry.update();
        }

        shooter.halt();
    }
}
