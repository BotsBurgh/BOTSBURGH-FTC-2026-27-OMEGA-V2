//package org.firstinspires.ftc.teamcode.teleops;
//
//import static com.pedropathing.ivy.Scheduler.schedule;
//
//import com.pedropathing.ivy.Scheduler;
//import com.pedropathing.math.Pose;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//
//import org.firstinspires.ftc.teamcode.commands.RobotCommands;
//import org.firstinspires.ftc.teamcode.config.PoseStorage;
//import org.firstinspires.ftc.teamcode.config.ShooterConfig;
//import org.firstinspires.ftc.teamcode.config.TeleopConfig;
//import org.firstinspires.ftc.teamcode.subsystems.Robot;
//
///**
// * TeleMAIN plus quick shooter velocity adjustment for pollen and nectar.
// *
// * DRIVER (gamepad1)
// *   Driving
// *     Left stick             move (field-relative)
// *     Right stick X          rotate
// *     Left trigger  > 0.5    slow mode
// *   Mechanisms
// *     Right bumper           intake in (+ transfer 0)
// *     Right trigger          intake out
// *     Left bumper            transfer forward
// *     Left trigger  > 0.1    transfer reverse
// *     A / B / X              stopper / nectar blocker / flower arm
// *   Shooting
// *     Y                      shooter on/off
// *     R3                     start/stop shoot sequence
// *     Dpad down              start/stop facing the goal
// *   Reset
// *     Share / Options        reset pose A / B (either gamepad)
// *
// * OPERATOR (gamepad2)
// *     Dpad left / right      trim aim (both together = clear)
// *     Dpad up / down         nudge nectar blocker (hold)
// *     A                      reset ball count to 0
// *     Left / right bumper    pollen / nectar mode
// *     Y / X                  faster / slower
// *     B                      reset the current mode to 0
// */
//@TeleOp(name = "TeleVELOCITY", group = "Drive")
//public class TeleopVelocity extends OpMode {
//
//    public static final Pose RESET_POSE_A = new Pose(12, 130, Math.toRadians(180));
//    public static final Pose RESET_POSE_B = new Pose(9, 5, Math.toRadians(180));
//
//    private static final double SLOW_MODE_TRIGGER = 0.5;
//    private static final double MECHANISM_TRIGGER = 0.1;
//    private static final double DEADBAND = 0.02;
//    private static final boolean HOLD_ON_RELEASE = false;
//    private static final double AIM_TRIM_STEP_DEG = 0.5;
//    private static final long TELEMETRY_PERIOD_NS = 100_000_000L;   // 10 Hz
//    private static final double VELOCITY_STEP = 20;      // same units as shooter velocity
//    private static final double MAX_OFFSET = 300;
//
//    // static, so your tuning survives stopping and restarting the OpMode
//    private static double pollenOffset = 0;
//    private static double nectarOffset = 0;
//
//    private Robot robot;
//    private RobotCommands commands;
//
//    private Pose startPose;
//    private boolean carriedPose = false;   // true if auto saved a pose
//
//    // Previous button states, so each press only triggers once
//    private boolean lastA, lastB, lastX, lastY, lastR3, lastDpadDown;
//    private boolean lastShare, lastOptions;
//    private boolean lastTrimLeft, lastTrimRight;
//
//    private boolean nectarMode = false;
//    private boolean lastFaster, lastSlower, lastOffsetReset;
//
//    private boolean lastShooting;
//    private long lastNectarNs = 0;
//    private long lastTelemetryNs = 0;
//
//    // ====================================================
//    // OpMode lifecycle
//    // ====================================================
//
//    @Override
//    public void init() {
//        Scheduler.reset();
//
//        carriedPose = PoseStorage.pose != null;
//        startPose = carriedPose ? PoseStorage.pose : RESET_POSE_B;
//
//        robot = new Robot(hardwareMap, startPose);
//        commands = robot.commands;
//
//        telemetry.setMsTransmissionInterval(250);
//        RobotCommands.SHOOT_TIMEOUT_S = 0.8;
//    }
//
//    @Override
//    public void init_loop() {
//        robot.follower.update();   // keeps the displayed pose live
//        Pose p = robot.getPose();
//        boolean poseOk = robot.reapplyStartPose();
//
//        telemetry.addData("Pose set OK", poseOk);
//        telemetry.addData("Start source", carriedPose ? "AUTO" : "RESET_POSE_B");
//        addPose("Expected", startPose);
//        addPose("Actual", p);
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//        robot.reapplyStartPose();   // again, now that the Pinpoint has finished calibrating
//        robot.useFieldHeading();    // same drive frame as the reset buttons
//        robot.update();
//    }
//
//    @Override
//    public void loop() {
//        // 1. Read the gamepads
//        handleDrive();
//        handleIntakeAndTransfer();
//        handleServos();
//        handleShooting();
//        handleVelocity();
//        handleAimTrim();
//        handlePoseReset();
//
//        // 2. Run the robot
//        robot.update();
//        Scheduler.execute();
//
//        // 3. Feedback to the drivers
//        updateRumble();
//        updateTelemetry();
//    }
//
//    @Override
//    public void stop() {
//        Scheduler.reset();
//        robot.stop();
//    }
//
//    // ====================================================
//    // Gamepad input
//    // ====================================================
//
//    private void handleDrive() {
//        boolean slow = gamepad1.left_trigger > SLOW_MODE_TRIGGER;
//        double scale = slow ? TeleopConfig.slowModeScale : 1.0;
//
//        double forward = deadband(-gamepad1.left_stick_y) * scale;
//        double lateral = deadband(-gamepad1.left_stick_x) * scale;
//
//        // While shooting, the aim controller handles turning
//        double turn = commands.isShooting() ? 0 : deadband(-gamepad1.right_stick_x) * scale;
//
//        robot.driveFieldCentric(forward, lateral, turn, HOLD_ON_RELEASE);
//    }
//
//    private void handleIntakeAndTransfer() {
//        boolean shooting = commands.isShooting();
//
//        // Transfer (the shoot sequence controls it while shooting)
//        if (!shooting) {
//            if (gamepad1.left_bumper) robot.setTransfer(1);
//            else if (gamepad1.left_trigger > MECHANISM_TRIGGER) robot.setTransfer(-1);
//            else robot.setTransfer(0);
//        }
//
//        // Intake
//        if (gamepad1.right_bumper) {
//            robot.setIntake(1);
//            if (!shooting) robot.setTransfer0(1);
//        } else if (gamepad1.right_trigger > MECHANISM_TRIGGER) {
//            robot.setIntake(-1);
//        } else {
//            robot.setIntake(0);
//        }
//    }
//
//    private void handleServos() {
//        if (gamepad1.a && !lastA) robot.toggleStopper();
//        if (gamepad1.b && !lastB) robot.toggleNectarBlocker();
//        if (gamepad1.x && !lastX) {
//            robot.toggleFlowerArm();
//            robot.servos.setNectarBlockerAuto();
//        }
//        lastA = gamepad1.a;
//        lastB = gamepad1.b;
//        lastX = gamepad1.x;
//
//        // Operator: fix the ball count if it gets off
////        if (gamepad2.a) robot.balls.setCount(0);
//
//        // Operator: hold to nudge the nectar blocker
//        long now = System.nanoTime();
//        double dt = lastNectarNs == 0 ? 0 : Math.min((now - lastNectarNs) / 1e9, 0.1);
//        lastNectarNs = now;
//
//        if (gamepad2.dpad_down) robot.nudgeNectarBlocker(TeleopConfig.nectarRatePerSec * dt);
//        else if (gamepad2.dpad_up) robot.nudgeNectarBlocker(-TeleopConfig.nectarRatePerSec * dt);
//    }
//
//    private void handleShooting() {
//        if (gamepad1.y && !lastY) robot.toggleShooter();
//
//        if (gamepad1.right_stick_button && !lastR3) {
//            schedule(commands.isShooting() ? commands.stopShoot() : commands.shoot());
//        }
//
//        if (gamepad1.dpad_down && !lastDpadDown) {
//            schedule(robot.isAiming() ? commands.cancelFaceGoal() : commands.faceGoal());
//        }
//
//        lastY = gamepad1.y;
//        lastR3 = gamepad1.right_stick_button;
//        lastDpadDown = gamepad1.dpad_down;
//    }
//
//    private void handleVelocity() {
//        if (gamepad2.left_bumper) nectarMode = false;
//        if (gamepad2.right_bumper) nectarMode = true;
//
//        boolean faster = gamepad2.y;
//        boolean slower = gamepad2.x;
//        boolean reset = gamepad2.b;
//
//        double offset = nectarMode ? nectarOffset : pollenOffset;
//
//        if (faster && !lastFaster) offset += VELOCITY_STEP;
//        if (slower && !lastSlower) offset -= VELOCITY_STEP;
//        if (reset && !lastOffsetReset) offset = 0;
//        offset = Math.max(-MAX_OFFSET, Math.min(MAX_OFFSET, offset));
//
//        if (nectarMode) nectarOffset = offset;
//        else pollenOffset = offset;
//
//        robot.shooter.velocityOffset = offset;
//
//        lastFaster = faster;
//        lastSlower = slower;
//        lastOffsetReset = reset;
//    }
//
//    private void handleAimTrim() {
//        boolean left = gamepad2.dpad_left;
//        boolean right = gamepad2.dpad_right;
//
//        if (left && right) {
//            if (!(lastTrimLeft && lastTrimRight)) {
//                robot.resetAimTrim();
//                gamepad2.rumble(200);
//            }
//        } else if (left && !lastTrimLeft) {
//            robot.adjustAimTrimDeg(AIM_TRIM_STEP_DEG);    // CCW
//            gamepad2.rumble(60);
//        } else if (right && !lastTrimRight) {
//            robot.adjustAimTrimDeg(-AIM_TRIM_STEP_DEG);   // CW
//            gamepad2.rumble(60);
//        }
//
//        lastTrimLeft = left;
//        lastTrimRight = right;
//    }
//
//    private void handlePoseReset() {
//        boolean share = gamepad1.share || gamepad2.share;
//        boolean options = gamepad1.options || gamepad2.options;
//
//        if (share && !lastShare) robot.resetPose(RESET_POSE_A);
//        if (options && !lastOptions) robot.resetPose(RESET_POSE_B);
//
//        lastShare = share;
//        lastOptions = options;
//    }
//
//    // ====================================================
//    // Driver feedback
//    // ====================================================
//
//    private void updateRumble() {
//        boolean shooting = commands.isShooting();
//
//        if (shooting) {
//            // Keep re-triggering a short rumble while shooting
//            if (!gamepad1.isRumbling()) gamepad1.rumble(70);
//            if (!gamepad2.isRumbling()) gamepad2.rumble(70);
//        } else if (lastShooting) {
//            gamepad1.stopRumble();
//            gamepad2.stopRumble();
//        }
//        lastShooting = shooting;
//    }
//
//    private void updateTelemetry() {
//        long now = System.nanoTime();
//        if (now - lastTelemetryNs <= TELEMETRY_PERIOD_NS) return;
//        lastTelemetryNs = now;
//
//        Pose p = robot.getPose();
//        telemetry.addData("Loop Hz", "%.0f", robot.getLoopHz());
//        telemetry.addData("Distance (in)", "%.1f", ShooterConfig.distanceToGoal(p));
//        telemetry.addData("Aim error (deg)", "%.1f", Math.toDegrees(robot.aimErrorRad()));
//        telemetry.addData("Shooter target", "%.0f", robot.shooter.getTargetVel());
//        telemetry.addData("Shooter actual", "%.0f", robot.shooter.getShooterVel());
//        addPose("Pose", p);
//        telemetry.addData("MODE", nectarMode ? "NECTAR" : "POLLEN");
//        telemetry.addData("Pollen offset", "%.0f", pollenOffset);
//        telemetry.addData("Nectar offset", "%.0f", nectarOffset);
////        telemetry.addData("Balls", robot.balls.getCo?unt());
////        telemetry.addData("Intake sensor (cm)", "%.1f", robot.balls.getDistanceCm());
//        telemetry.update();
//    }
//
//    private void addPose(String label, Pose p) {
//        telemetry.addData(label, "%.1f, %.1f, %.1f deg",
//                p.x(), p.y(), Math.toDegrees(p.heading()));
//    }
//
//    private static double deadband(double v) {
//        return Math.abs(v) < DEADBAND ? 0 : v;
//    }
//}