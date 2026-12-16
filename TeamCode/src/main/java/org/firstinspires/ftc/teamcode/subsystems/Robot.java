package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.BallCounter;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.turret.Hood;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotCalculator;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotSolution;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

import java.util.List;

/** Owns all the hardware. OpModes and commands talk to the robot through this class. */
public class Robot {

    public static final double DRIVER_FORWARD_RAD = Math.toRadians(0);
    private static final double REINIT_FLASH_S = 1.0;

    // ---------------- Subsystems ----------------
    public final Follower follower;
    public final Intake intake;
    public final Transfer transfer;
    public final Shooter shooter;
    public final Hood hood;
    public final Turret turret;
    public final intakeServos servos;
    public final BallCounter balls;
    public final ShotCalculator calc = new ShotCalculator();
    public final RobotCommands commands;

    private final AimController aim = new AimController();
    private final List<LynxModule> hubs;
    private final Pose startPose;

    // ---------------- State ----------------
    private ShotSolution sol;
    private long turretAimedSinceNs = 0;
    private double headingOffset = 0;
    private boolean transferOn = false;
    private long reinitUntilNs = 0;
    private long lastLoopNs = 0;
    private double loopHz = 0;
    private int intakeDir = 0;
    private boolean wasShooting = false;

    public Robot(HardwareMap hardwareMap, Pose startPose) {
        this.startPose = startPose;

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        follower.update();

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        hood = new Hood(hardwareMap);
        turret = new Turret(hardwareMap, () -> intake.position());   // after intake
        servos = new intakeServos(hardwareMap);
        balls = new BallCounter(hardwareMap);

        sol = calc.solve(follower.pose(), 0, 0);
        commands = new RobotCommands(this);   // last, because it uses everything above
    }

    // ====================================================
    // Lifecycle
    // ====================================================

    /** Call once every loop. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        updateLoopRate();
        follower.update();
        updateBallCount();
        updateTargets();
        shooter.update();
        updateStatusLight();
    }

    public void stop() {
        aim.setAiming(false);
        shooter.halt();
        turret.stop();
        intake.stop();
        transfer.stop();
        servos.updateLight(false, false, false, false);
    }

    private void updateLoopRate() {
        long now = System.nanoTime();
        if (lastLoopNs != 0) {
            double instantHz = 1e9 / (now - lastLoopNs);
            loopHz = loopHz == 0 ? instantHz : 0.9 * loopHz + 0.1 * instantHz;
        }
        lastLoopNs = now;
    }

    private void updateBallCount() {
        balls.update(intakeDir);
        boolean shooting = commands.isShooting();
        if (wasShooting && !shooting) balls.setCount(0);   // assume we shot everything
        wasShooting = shooting;
    }

    /** Solve once, then hand each subsystem its number. */
    private void updateTargets() {
        double vx = follower.velocity().vx;
        double vy = follower.velocity().vy;
        double omegaRad = follower.velocity().omega;

        sol = calc.solve(follower.pose(), vx, vy);

        boolean track = aim.isAiming() || shooter.isEnabled() || ShooterConfig.idleSameAsShoot;

        shooter.setTarget(sol.flywheel);
        if (track) hood.set(sol.hood);       // not tracking -> hood holds its position (also through init)
        aim.setError(sol.aimErrorRad);

        long now = System.nanoTime();
        if (TurretConfig.turretMotorEnabled) {
            turret.update(Math.toDegrees(sol.aimErrorRad), Math.toDegrees(omegaRad), track);
            boolean ok = track && turret.isOnTarget(TurretConfig.aimToleranceDeg);
            if (ok) { if (turretAimedSinceNs == 0) turretAimedSinceNs = now; }
            else turretAimedSinceNs = 0;
        } else {
            turret.update(0, 0, false);      // turret parks, the chassis does the aiming
            turretAimedSinceNs = 0;
            if (track) aim.updateSettle(now, omegaRad);
            else aim.resetSettle();
        }
    }

    private void updateStatusLight() {
        boolean reinitFlash = System.nanoTime() < reinitUntilNs;
        servos.updateLight(commands.isShooting(), commands.isFeeding(), transferOn, reinitFlash);
    }

    public double getLoopHz() { return loopHz; }

    // ====================================================
    // Pose
    // ====================================================

    public Pose getPose() { return follower.pose(); }
    public ShotSolution solution() { return sol; }   // for telemetry

    public void resetPose(Pose pose) {
        setAiming(false);
        follower.setPose(pose);
        useFieldHeading();
        reinitUntilNs = System.nanoTime() + (long) (REINIT_FLASH_S * 1e9);
    }

    /** Sets the start pose, retrying for up to 0.5 s. Returns false if it never took. */
    public boolean reapplyStartPose() {
        long end = System.nanoTime() + 500_000_000L;
        do {
            follower.setPose(startPose);
            follower.update();
            Pose p = follower.pose();
            if (Math.hypot(p.x() - startPose.x(), p.y() - startPose.y()) < 1.0) return true;
            try { Thread.sleep(10); } catch (InterruptedException e) { return false; }
        } while (System.nanoTime() < end);
        return false;
    }

    // ====================================================
    // Drive
    // ====================================================

    public void zeroHeading() { headingOffset = follower.pose().heading() - DRIVER_FORWARD_RAD; }
    public void useFieldHeading() { headingOffset = DRIVER_FORWARD_RAD; }
    public double getFieldHeading() { return follower.pose().heading() - headingOffset; }

    public void driveFieldCentric(double forward, double lateral, double turn,
                                  boolean holdOnRelease) {
        // Chassis aiming only when the turret motor is off; turning the stick hard cancels it
        if (!TurretConfig.turretMotorEnabled) {
            if (aim.isAiming() && Math.abs(turn) > TurretConfig.aimCancelInput) aim.setAiming(false);
            if (aim.isAiming()) turn = aim.turnPower();
        }

        DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, getFieldHeading());

        if (holdOnRelease) ManualDrive.driveOrHold(follower, powers);
        else follower.manual(powers);
    }

    // ====================================================
    // Aim
    // ====================================================

    public void setAiming(boolean on) {
        aim.setAiming(on);
        turretAimedSinceNs = 0;
        if (on) aim.setError(sol.aimErrorRad);
    }
    public boolean isAiming() { return aim.isAiming(); }
    public double aimErrorRad() { return sol.aimErrorRad; }

    public boolean isAimed() {
        if (TurretConfig.turretMotorEnabled) {
            return turretAimedSinceNs != 0
                    && System.nanoTime() - turretAimedSinceNs > TurretConfig.aimSettleMs * 1e6;
        }
        return aim.isAimed();
    }

    public void adjustAimTrimDeg(double deg) { calc.adjustAimTrimDeg(deg); }
    public void resetAimTrim() { calc.resetAimTrim(); }
    public double getAimTrimDeg() { return calc.getAimTrimDeg(); }

    public void setDistanceOverride(double d) { calc.setDistanceOverride(d); }
    public void clearDistanceOverride() { calc.clearDistanceOverride(); }

    // ====================================================
    // Shooter
    // ====================================================

    public void toggleShooter() { setShooter(!shooter.isEnabled()); }
    public boolean isShooterActive() { return shooter.isEnabled(); }

    public void setShooter(boolean on) {
        shooter.setEnabled(on);
        aim.resetSettle();
        turretAimedSinceNs = 0;
    }

    // ====================================================
    // Intake and transfer   (dir: 1 = forward, -1 = reverse, 0 = stop)
    // ====================================================

    private boolean intakeBlocked() { return balls.isFull() && !commands.isShooting(); }

    public void setIntake(int dir) {
        if (dir > 0 && intakeBlocked()) dir = 0;
        intakeDir = Integer.signum(dir);
        if (dir > 0) intake.forward();
        else if (dir < 0) intake.reverse();
        else intake.stop();
    }

    public void setTransfer(int dir) {
        transferOn = dir != 0;
        if (dir > 0) transfer.forward();
        else if (dir < 0) transfer.reverse();
        else transfer.stop();
    }

    public void setTransfer0(int dir) {
        if (dir > 0 && intakeBlocked()) dir = 0;
        transferOn = dir != 0;
        if (dir > 0) transfer.transfer0forward();
        else if (dir < 0) transfer.transfer0reverse();
        else transfer.stop0();      // only stop transfer 0, not the feed motor
    }

    public void setTransfer1(int dir) {
        transferOn = dir != 0;
        if (dir > 0) transfer.transfer1forward();
        else if (dir < 0) transfer.transfer1reverse();
        else transfer.stop1();
    }

    // ====================================================
    // Servos
    // ====================================================

    public void toggleStopper() { servos.toggleStopper(); }
    public void toggleNectarBlocker() { servos.toggleNectarBlocker(); }
    public void toggleFlowerArm() { servos.toggleFlowerArm(); }
    public void nudgeNectarBlocker(double delta) { servos.nudgeNectarBlocker(delta); }

    public double getNectarBlockerPos() { return servos.getNectarBlockerPos(); }
    public boolean isStopperOpen() { return servos.isStopperOpen(); }
    public boolean isNectarBlockerOpen() { return servos.isNectarBlockerOpen(); }
    public boolean isFlowerArmOpen() { return servos.isFlowerArmOpen(); }
}