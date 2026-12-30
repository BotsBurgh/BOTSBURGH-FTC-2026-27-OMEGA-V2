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
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.turret.Hood;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotCalculator;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotSolution;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

import java.util.List;

//owns everything in the robot
public class Robot {

    public static final double DRIVER_FORWARD_RAD = 0;
    private static final double REINIT_FLASH_S = 1.0;

    // subsystems
    public final Follower follower;
    public final Intake intake;
    public final Transfer transfer;
    public final Shooter shooter;
    public final Hood hood;
    public final Turret turret;
    public final intakeServos servos;
    public final ShotCalculator calc = new ShotCalculator();
    public final RobotCommands commands;

    private final AimController aim = new AimController();
    private final List<LynxModule> hubs;
    private final Pose startPose;
    private boolean runAll = false;
    // states
    private ShotSolution sol;
    private long turretAimedSinceNs = 0;
    private double headingOffset = 0;
    private long reinitUntilNs = 0;

    private boolean alwaysTrack = false;

    public void toggleAlwaysTrack() { alwaysTrack = !alwaysTrack; }
    public boolean isAlwaysTracking() { return alwaysTrack; }

    public Robot(HardwareMap hardwareMap, Pose startPose) {
        this.startPose = startPose;

        // manual bulk cachingl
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
        turret = new Turret(hardwareMap, () -> intake.position());  //make sure the intake is on or atleast named
        servos = new intakeServos(hardwareMap);

        sol = calc.solve(follower.pose(), 0, 0);
        commands = new RobotCommands(this);   // PUT THIS last so everything esle runs first
    }

   //lifecycle

    //once every loop
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();   //refresh

        follower.update();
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
        servos.updateLight(false, false, false);
    }

   //perloop updates

    //solves teh shots
    private void updateTargets() {
        double vx = follower.velocity().vx;
        double vy = follower.velocity().vy;
        double omegaRad = follower.velocity().omega;

        sol = calc.solve(follower.pose(), vx, vy);

        //active if we want these things to be doing something
        boolean active = aim.isAiming() || shooter.isEnabled()
                || ShooterConfig.idleSameAsShoot || alwaysTrack;
        shooter.setTarget(runAll ? ShooterConfig.MAX_VELOCITY : sol.flywheel);
        aim.setError(sol.aimErrorRad);

        if (active) {
            hood.set(ShotCalculator.compensateHood(
                    sol.hood,
                    shooter.getShooterVel(),
                    sol.flywheel,
                    commands.isFeeding()));
        }

        if (TurretConfig.turretMotorEnabled) updateTurretAim(active, omegaRad);
        else updateChassisAim(active, omegaRad);
    }

   //does aiming
    private void updateTurretAim(boolean active, double omegaRad) {
        turret.update(Math.toDegrees(sol.aimErrorRad), Math.toDegrees(omegaRad), active);

        boolean onTarget = active && turret.isOnTarget(TurretConfig.aimToleranceDeg);
        if (!onTarget) turretAimedSinceNs = 0;
        else if (turretAimedSinceNs == 0) turretAimedSinceNs = System.nanoTime();
    }

    //lets pray we dont use this
    private void updateChassisAim(boolean active, double omegaRad) {
        turret.update(0, 0, false);
        turretAimedSinceNs = 0;

        if (active) aim.updateSettle(System.nanoTime(), omegaRad);
        else aim.resetSettle();
    }

    private void updateStatusLight() {
        boolean reinitFlash = System.nanoTime() < reinitUntilNs;
        servos.updateLight(commands.isShooting(), commands.isFeeding(), reinitFlash);
    }

   //ppose

    public Pose getPose() { return follower.pose(); }
    public ShotSolution solution() { return sol; }   // for telemetry

   //reflash light
    public void resetPose(Pose pose) {
        setAiming(false);
        follower.setPose(pose);
        useFieldHeading();
        reinitUntilNs = System.nanoTime() + (long) (REINIT_FLASH_S * 1e9);
    }

    //ON:Y at start of tele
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

   //drive
    //makes forward the drivers heading
    public void zeroHeading() { headingOffset = follower.pose().heading() - DRIVER_FORWARD_RAD; }

  //foreward the drivers foreward
    public void useFieldHeading() { headingOffset = DRIVER_FORWARD_RAD; }

    public double getFieldHeading() { return follower.pose().heading() - headingOffset; }

    public void driveFieldCentric(double forward, double lateral, double turn, boolean holdOnRelease) {
       //cancel if ovveride
        if (!TurretConfig.turretMotorEnabled) {
            if (aim.isAiming() && Math.abs(turn) > TurretConfig.aimCancelInput) aim.setAiming(false);
            if (aim.isAiming()) turn = aim.turnPower();
        }

        DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, getFieldHeading());

        if (holdOnRelease) ManualDrive.driveOrHold(follower, powers);
        else follower.manual(powers);
    }

  //aim

    public void setAiming(boolean on) {
        aim.setAiming(on);
        turretAimedSinceNs = 0;
        if (on) aim.setError(sol.aimErrorRad);
    }

    public boolean isAiming() { return aim.isAiming(); }
    public double aimErrorRad() { return sol.aimErrorRad; }

    public boolean isAimed() {
        if (TurretConfig.turretMotorEnabled) {
            boolean settled = System.nanoTime() - turretAimedSinceNs > TurretConfig.aimSettleMs * 1e6;
            return turretAimedSinceNs != 0 && settled;
        }
        return aim.isAimed();
    }

    public void adjustAimTrimDeg(double deg) { calc.adjustAimTrimDeg(deg); }
    public void resetAimTrim() { calc.resetAimTrim(); }
    public double getAimTrimDeg() { return calc.getAimTrimDeg(); }

    public void setDistanceOverride(double d) { calc.setDistanceOverride(d); }
    public void clearDistanceOverride() { calc.clearDistanceOverride(); }

   //bang bang bang boii

    public void toggleShooter() { setShooter(!shooter.isEnabled()); }
    public boolean isShooterActive() { return shooter.isEnabled(); }

    public void setShooter(boolean on) {
        shooter.setEnabled(on);
        aim.resetSettle();
        turretAimedSinceNs = 0;
    }

 //run intake and tarnsfer

    public void setIntake(int dir) {
        if (dir > 0) intake.forward();
        else if (dir < 0) intake.reverse();
        else intake.stop();
    }

   //move transfers
    public void setTransfer(int dir) {
        if (dir > 0) transfer.forward();
        else if (dir < 0) transfer.reverse();
        else transfer.stop();
    }
//ife we decide to use two transfers
    public void setTransfer0(int dir) {
        if (dir > 0) transfer.transfer0forward();
        else if (dir < 0) transfer.transfer0reverse();
        else transfer.stop0();
    }
    //ahem, dont look at this
    public void explode(boolean on) {
        runAll = on;
        setIntake(on ? 1 : 0);
        setTransfer(on ? 1 : 0);
        setShooter(on);
        setAiming(on);
        if (on != servos.isStopperOpen()) servos.toggleStopper();   // open when on, closed when off
    }

    private void updateTargets(boolean b, int i) {
    }


   //SERVGOS

    public void toggleStopper() { servos.toggleStopper(); }
    public void toggleFlowerArm() { servos.toggleFlowerArm(); }

    public boolean isStopperOpen() { return servos.isStopperOpen(); }
    public boolean isFlowerArmOpen() { return servos.isFlowerArmOpen(); }
}