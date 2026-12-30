package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.turret.Hood;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;

@TeleOp(name = "intake_transfer_shooting_hood-obvpoints-", group = "testerboiii")
public class ShooterTest extends OpMode {

    private static final double VELOCITY_STEP = 10;
    private static final double HOOD_STEP = 0.05;
    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;

    private Shooter shooter;
    private Hood hood;
    private Intake intake;
    private Transfer transfer;
    private intakeServos servos;

    private double hoodPosition;
    private boolean shooterOn, intakeOn, transferOn, stopperOpen;

    private boolean lastX, lastA, lastB, lastY, lastRB, lastLB, lastUp, lastDown;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        hood = new Hood(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        servos = new intakeServos(hardwareMap);

        hoodPosition = ShooterConfig.manualHood;
        shooter.setTarget(ShooterConfig.manualVelocity);
        setHood(hoodPosition);
        setStopper(false);

        telemetry.addLine("X shooter | A intake | B transfer | Y stopper");
        telemetry.addLine("RB/LB velocity | Dpad up/down hood");
    }

    @Override
    public void loop() {
        // ---- Toggles (edge detected) ----
        if (gamepad1.x && !lastX) { shooterOn = !shooterOn; shooter.setEnabled(shooterOn); }
        if (gamepad1.a && !lastA) intakeOn = !intakeOn;
        if (gamepad1.b && !lastB) transferOn = !transferOn;
        if (gamepad1.y && !lastY) { stopperOpen = !stopperOpen; setStopper(stopperOpen); }

        // ---- Velocity ----
        if (gamepad1.right_bumper && !lastRB) ShooterConfig.manualVelocity += VELOCITY_STEP;
        if (gamepad1.left_bumper && !lastLB) ShooterConfig.manualVelocity -= VELOCITY_STEP;
        ShooterConfig.manualVelocity = Math.max(ShooterConfig.MIN_VELOCITY,
                Math.min(ShooterConfig.MAX_VELOCITY, ShooterConfig.manualVelocity));
        shooter.setTarget(ShooterConfig.manualVelocity);

        // ---- Hood ----
        if (gamepad1.dpad_up && !lastUp) hoodPosition += HOOD_STEP;
        if (gamepad1.dpad_down && !lastDown) hoodPosition -= HOOD_STEP;
        hoodPosition = Math.max(0.0, Math.min(1.0, hoodPosition));
        setHood(hoodPosition);
        ShooterConfig.manualHood = hoodPosition;

        // ---- Remember button states ----
        lastX = gamepad1.x;  lastA = gamepad1.a;  lastB = gamepad1.b;  lastY = gamepad1.y;
        lastRB = gamepad1.right_bumper;  lastLB = gamepad1.left_bumper;
        lastUp = gamepad1.dpad_up;  lastDown = gamepad1.dpad_down;

        // ---- Apply outputs ----
        setIntake(intakeOn ? INTAKE_POWER : 0);
        setTransfer(transferOn ? TRANSFER_POWER : 0);
        shooter.update();

        // ---- Telemetry ----
        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Target / Actual", "%.0f / %.0f", shooter.getTargetVel(), shooter.getShooterVel());
        telemetry.addData("Motor Power", "%.2f", shooter.getPower());
        telemetry.addData("Up To Speed", shooter.isUpToSpeed());
        telemetry.addData("Hood", "%.2f", hoodPosition);
        telemetry.addData("Intake", intakeOn ? "ON" : "off");
        telemetry.addData("Transfer", transferOn ? "ON" : "off");
        telemetry.addData("Stopper", stopperOpen ? "OPEN" : "closed");
        telemetry.addData("kS / kV / kP", "%.3f / %.5f / %.5f",
                ShooterConfig.kS, ShooterConfig.kV, ShooterConfig.kP);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.halt();
        setIntake(0);
        setTransfer(0);
    }

    private void setHood(double pos)       { hood.set(pos); }
    private void setIntake(double power)   { intake.setPower(power); }
    private void setTransfer(double power) { transfer.setPower(power); }
    private void setStopper(boolean open)  { servos.setStopperOpen(open); }
}