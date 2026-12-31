package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TeleopConfig;
import org.firstinspires.ftc.teamcode.config.TuneConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotCalculator;   // <- check this package

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Tune el Teleop", group = "testerboiii")
public class TuneTeleop extends OpMode {

    private enum Mode { TABLE, FLYWHEEL, TURRET, TICKS }

    private Robot robot;
    private RobotCommands commands;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    private Mode mode = Mode.TABLE;

    // table recording
    private final List<double[]> points = new ArrayList<>();   // {distance, velocity, hood}

    // flywheel step test
    private boolean stepRunning = false;
    private long stepStartMs;

    // turret step test
    private boolean turretHigh = false;

    // ticks calibration
    private CRServo s1, s2;
    private double lastServoP = Double.NaN;
    private double savedMaxPower = Double.NaN;
    private double calA = Double.NaN, calB = Double.NaN;

    private final boolean[] last = new boolean[24];
    private long lastTelemetryNs = 0;

    private boolean edge(boolean now, int i) {
        boolean e = now && !last[i];
        last[i] = now;
        return e;
    }

    // ============================================================
    @Override
    public void init() {
        Scheduler.reset();
        Pose saved = PoseStorage.consume();
        robot = new Robot(hardwareMap, saved != null ? saved : TeleopMain.RESET_POSE_B);
        commands = robot.commands;
        s1 = hardwareMap.get(CRServo.class, "aimer1");
        s2 = hardwareMap.get(CRServo.class, "aimer2");
        ShooterConfig.manualMode = true;
        if (!robot.isAlwaysTracking()) robot.toggleAlwaysTrack();   // keeps the turret tracking without the shooter on
        telemetry.setMsTransmissionInterval(250);
    }

    @Override
    public void init_loop() {
        robot.reapplyStartPose();
        telemetry.addLine("gamepad2 SHARE = next mode: TABLE > FLYWHEEL > TURRET > TICKS");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.reapplyStartPose();
        robot.useFieldHeading();
        robot.update();
    }

    // ============================================================
    @Override
    public void loop() {
        // read every edge once per loop so the "last" flags stay correct
        boolean g2Share = edge(gamepad2.share, 0);
        boolean g2RB = edge(gamepad2.right_bumper, 1), g2LB = edge(gamepad2.left_bumper, 2);
        boolean g2Up = edge(gamepad2.dpad_up, 3), g2Down = edge(gamepad2.dpad_down, 4);
        boolean g2Left = edge(gamepad2.dpad_left, 5), g2Right = edge(gamepad2.dpad_right, 6);
        boolean g2A = edge(gamepad2.a, 7), g2B = edge(gamepad2.b, 8);
        boolean g2X = edge(gamepad2.x, 9), g2Y = edge(gamepad2.y, 10);
        boolean g2R3 = edge(gamepad2.right_stick_button, 11);
        boolean g1Y = edge(gamepad1.y, 12), g1R3 = edge(gamepad1.right_stick_button, 13);
        boolean g1A = edge(gamepad1.a, 14), g1Options = edge(gamepad1.options, 15);

        if (g2Share) setMode(Mode.values()[(mode.ordinal() + 1) % Mode.values().length]);

        // ---- Driving, intake, transfer, shooting (same as TeleopMain) ----
        double scale = gamepad1.left_trigger > 0.5 ? TeleopConfig.slowModeScale : 1.0;
        robot.driveFieldCentric(-gamepad1.left_stick_y * scale, -gamepad1.left_stick_x * scale,
                -gamepad1.right_stick_x * scale, false);

        int intakeDir = gamepad1.right_bumper ? 1 : (gamepad1.right_trigger > 0.1 ? -1 : 0);
        robot.setIntake(intakeDir);
        if (!commands.isShooting()) {
            int feedDir = gamepad1.left_bumper ? 1 : (gamepad1.dpad_up ? -1 : 0);
            if (feedDir != 0) robot.setTransfer(feedDir);
            else robot.setTransfer0(intakeDir > 0 ? 1 : 0);
        }
        if (g1A) robot.toggleStopper();
        if (g1Y) robot.toggleShooter();
        if (g1R3) schedule(commands.isShooting() ? commands.stopShoot() : commands.shoot());
        if (g1Options) robot.resetPose(TeleopMain.RESET_POSE_B);

        // ---- Tuning inputs shared by every mode (gamepad2) ----
        if (g2RB) ShooterConfig.manualVelocity += 10;
        if (g2LB) ShooterConfig.manualVelocity -= 10;
        ShooterConfig.manualVelocity = clamp(ShooterConfig.manualVelocity,
                ShooterConfig.MIN_VELOCITY, ShooterConfig.MAX_VELOCITY);
        if (g2Up) ShooterConfig.manualHood += 0.01;
        if (g2Down) ShooterConfig.manualHood -= 0.01;
        ShooterConfig.manualHood = clamp(ShooterConfig.manualHood, 0, 1);

        if (g2A) ShooterConfig.manualMode = !ShooterConfig.manualMode;   // false = use the look-up table
        if (g2B) ShotCalculator.sotmEnabled = !ShotCalculator.sotmEnabled;

        switch (mode) {
            case TABLE:
                if (g2Left) recordPoint();
                if (g2Right && !points.isEmpty()) points.remove(points.size() - 1);
                break;
            case FLYWHEEL:
                if (g2X) { stepRunning = !stepRunning; stepStartMs = System.currentTimeMillis(); }
                if (stepRunning) {
                    long phase = (System.currentTimeMillis() - stepStartMs) / (long) (TuneConfig.stepPeriodS * 1000);
                    ShooterConfig.manualMode = true;
                    ShooterConfig.manualVelocity = (phase % 2 == 1) ? TuneConfig.stepHigh : TuneConfig.stepLow;
                }
                break;
            case TURRET:
                if (g2X) {
                    turretHigh = !turretHigh;
                    robot.resetAimTrim();
                    if (turretHigh) robot.adjustAimTrimDeg(TuneConfig.turretStepDeg);
                }
                break;
            case TICKS:
                handleTicks(g2Y, g2R3);
                break;
        }

        robot.update();
        Scheduler.execute();

        // ---- Graphs (Panels) ----
        panels.debug("shooter/target", robot.shooter.getTargetVel());
        panels.debug("shooter/actual", robot.shooter.getShooterVel());
        panels.debug("shooter/power", robot.shooter.getPower() * 1000);
        panels.debug("turret/angle", robot.turret.getAngleDeg());
        panels.debug("turret/target", robot.turret.getTargetDeg());
        panels.debug("turret/desired", robot.turret.getDesiredDeg());
        panels.update(telemetry);

        showTelemetry();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        leaveTicks();
        robot.stop();
    }

    // ============================================================
    // Modes
    // ============================================================
    private void setMode(Mode next) {
        if (mode == Mode.TICKS) leaveTicks();
        if (mode == Mode.FLYWHEEL) stepRunning = false;
        mode = next;
        if (mode == Mode.TICKS) {
            savedMaxPower = TurretConfig.maxPower;
            TurretConfig.maxPower = 0;           // robot's turret control goes limp
            calA = Double.NaN;
            calB = Double.NaN;
        }
    }

    private void leaveTicks() {
        if (!Double.isNaN(savedMaxPower)) {
            driveServos(0);
            TurretConfig.maxPower = savedMaxPower;
            savedMaxPower = Double.NaN;
        }
    }

    // ============================================================
    // Table recording
    // ============================================================
    private void recordPoint() {
        points.add(new double[]{robot.solution().distance, ShooterConfig.manualVelocity, ShooterConfig.manualHood});
        RobotLog.ii("TUNE", tableString().replace("\n", " "));
    }

    /** Sorted by distance, ready to paste into ShooterConfig. */
    private String tableString() {
        List<double[]> s = new ArrayList<>(points);
        s.sort((a, b) -> Double.compare(a[0], b[0]));
        StringBuilder d = new StringBuilder("tableD = {"), v = new StringBuilder("tableV = {"),
                h = new StringBuilder("tableH = {");
        for (int i = 0; i < s.size(); i++) {
            String sep = i == 0 ? "" : ", ";
            d.append(sep).append(String.format(Locale.US, "%.1f", s.get(i)[0]));
            v.append(sep).append(String.format(Locale.US, "%.0f", s.get(i)[1]));
            h.append(sep).append(String.format(Locale.US, "%.2f", s.get(i)[2]));
        }
        return d + "};\n" + v + "};\n" + h + "};";
    }

    // ============================================================
    // Ticks calibration: turn the turret a known angle, get encoderRevsPerTurretRev
    // ============================================================
    private void handleTicks(boolean mark, boolean apply) {
        driveServos(-gamepad2.left_stick_y * TuneConfig.calServoPower);   // or turn it by hand

        double raw = robot.intake.position();
        if (mark) {
            if (Double.isNaN(calA)) calA = raw;
            else if (Double.isNaN(calB)) calB = raw;
            else { calA = Double.NaN; calB = Double.NaN; }
        }
        if (apply && !Double.isNaN(calA) && !Double.isNaN(calB)) {
            TurretConfig.encoderRevsPerTurretRev = calcRatio();
        }
    }

    private double calcRatio() {
        double revs = Math.abs(calB - calA) / TurretConfig.encoderTicksPerRev;
        return revs / (TuneConfig.calDegrees / 360.0);
    }

    private void driveServos(double p) {
        if (p == lastServoP) return;
        lastServoP = p;
        if (TurretConfig.invertServos) p = -p;
        s1.setPower(p);
        s2.setPower(TurretConfig.servo2Inverted ? -p : p);
    }

    // ============================================================
    // Telemetry
    // ============================================================
    private void showTelemetry() {
        long now = System.nanoTime();
        if (now - lastTelemetryNs < 250_000_000L) return;
        lastTelemetryNs = now;

        telemetry.addData("MODE", mode);
        telemetry.addData("Manual mode (A)", ShooterConfig.manualMode ? "MANUAL" : "LOOK-UP TABLE");
        telemetry.addData("SOTM (B)", ShotCalculator.sotmEnabled);
        Pose p = robot.getPose();
        telemetry.addData("Pose x/y/heading", "%.1f, %.1f, %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Distance / eff", "%.1f / %.1f", robot.solution().distance, robot.solution().effDistance);
        telemetry.addData("Table says vel / hood", "%.0f / %.2f", robot.solution().flywheel, robot.solution().hood);
        telemetry.addData("Manual vel / hood", "%.0f / %.2f", ShooterConfig.manualVelocity, ShooterConfig.manualHood);
        telemetry.addData("Flywheel target / actual", "%.0f / %.0f", robot.shooter.getTargetVel(), robot.shooter.getShooterVel());
        telemetry.addData("Aim trim (deg)", "%.1f", robot.getAimTrimDeg());

        switch (mode) {
            case TABLE:
                telemetry.addLine("G2: RB/LB vel | dpad up/down hood | dpad LEFT record | dpad RIGHT undo");
                telemetry.addData("Points", points.size());
                if (!points.isEmpty()) telemetry.addLine(tableString());
                break;
            case FLYWHEEL:
                telemetry.addLine("G1 Y = shooter on, then G2 X = start/stop the low/high step. Edit kP/kS/kV in Panels.");
                telemetry.addData("Step running", stepRunning);
                telemetry.addData("kS / kV / kP", "%.3f / %.6f / %.5f", ShooterConfig.kS, ShooterConfig.kV, ShooterConfig.kP);
                break;
            case TURRET:
                telemetry.addLine("G2 X = step the aim by TuneConfig.turretStepDeg. Edit TurretConfig kP/kD/kS in Panels.");
                telemetry.addData("Angle / target / desired", "%.1f / %.1f / %.1f",
                        robot.turret.getAngleDeg(), robot.turret.getTargetDeg(), robot.turret.getDesiredDeg());
                telemetry.addData("kP / kD / kS", "%.4f / %.5f / %.3f", TurretConfig.kP, TurretConfig.kD, TurretConfig.kS);
                break;
            case TICKS:
                telemetry.addLine("Turret is limp (maxPower 0). Push it by hand, or G2 left stick drives it.");
                telemetry.addLine("G2 Y = mark A, then turn TuneConfig.calDegrees, Y = mark B (Y again = reset). G2 R3 = apply");
                telemetry.addData("Raw ticks", "%.0f", (double) robot.intake.position());
                telemetry.addData("Mark A / B", "%.0f / %.0f", calA, calB);
                if (!Double.isNaN(calA) && !Double.isNaN(calB)) {
                    telemetry.addData("Delta ticks (signed)", "%.0f", calB - calA);
                    telemetry.addData("Ticks per turret deg", "%.2f", Math.abs(calB - calA) / TuneConfig.calDegrees);
                    telemetry.addData("encoderRevsPerTurretRev", "%.4f", calcRatio());
                }
                telemetry.addData("Current ratio in use", "%.4f", TurretConfig.encoderRevsPerTurretRev);
                break;
        }
        telemetry.update();
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}