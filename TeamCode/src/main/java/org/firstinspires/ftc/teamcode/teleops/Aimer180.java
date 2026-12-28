package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

@TeleOp(name = "Turret AutoTuner", group = "tune")
public class Aimer180 extends OpMode {

    private static final String SERVO_1_NAME = "aimer1";
    private static final String SERVO_2_NAME = "aimer2";
    private static final String ENCODER_MOTOR_NAME = "intake";

    //Idk if we have physical stops. If we do, then this boolean should be true
    private static final boolean MEASURE_HARDSTOPS = false;
    private static final double KNOWN_TOTAL_SWEEP_DEG = 340.0; // Total angle between stops (e.g., -170 to +170)

    // ---- Safety & Tuning Constants ----
    private static final double MAX_POWER = 0.30;               // Max servo power to prevent snaps
    private static final double KS_START = 0.01;                // Initial Ks that will be incremented
    private static final double KS_STEP = 0.005;                // The increment to Ks each step
    private static final double KS_MOVE_THRESHOLD_TICKS = 15.0; // Minimum tick movement to finalize Ks
    private static final double STEP_TARGET_DEG = 45.0;         // Angle movement for PD testing
    private static final int MAX_TUNING_TRIALS = 8;             // Total tuning moves before stopping

    // Runs automatically
    private enum State {
        FIND_HARDSTOP_POS, // Finds the positive hardstop
        FIND_HARDSTOP_NEG, // Finds the negative hardstop
        FIND_KS,           // Finds Ks
        TUNE_PD_MOVE,      // Movement for PD
        TUNE_PD_EVAL,      // Adjustment for PD
        DONE               // Halts all servos and displays final values
    }

    // If the hardstop is true, it starts with that, otherwise, it goes straight to Ks tuning.
    private State state = MEASURE_HARDSTOPS ? State.FIND_HARDSTOP_POS : State.FIND_KS;

    // Some rq object declaration
    private CRServo servo1, servo2;
    private DcMotorEx encoder;

    // Sensor tracking
    private double zeroTicks = 0;       // Encoder reading treated as 0 degrees
    private double lastTicks = 0;       // Previous loop's raw ticks (used to detect stalling)
    private double lastAngleDeg = 0;    // Previous loop's angle (used to compute velocity)
    private double velDps = 0;          // Smoothed turret angular velocity in deg/s
    private double estRatio = TurretConfig.encoderRevsPerTurretRev; // Gear ratio estimate

    // Hardstop tracking
    private double maxTicks = 0, minTicks = 0;
    private long stallStartNs = 0;      // Timestamp of when the encoder stopped moving

    // Initial values
    private double kS = KS_START;
    private double kP = TurretConfig.kP;
    private double kD = TurretConfig.kD;

    // Tracking of recorded values
    private double targetDeg = 0;       // Current goal angle (alternates between 45 and 0 deg)
    private double maxOvershootDeg = 0; // Worst overshoot recorded during the current move
    private int trial = 0;              // How many tuning moves have completed
    private int settleCount = 0;        // Consecutive loops spent settled inside tolerance
    private long stateStartNs = 0;      // When the current state began (used for timeouts)
    private long lastLoopNs = 0;        // Previous loop timestamp (used to calculate dt)

    @Override
    public void init() {
        // Look up the two CR servos and the motor port reading the through-bore encoder
        servo1 = hardwareMap.get(CRServo.class, SERVO_1_NAME);
        servo2 = hardwareMap.get(CRServo.class, SERVO_2_NAME);
        encoder = hardwareMap.get(DcMotorEx.class, ENCODER_MOTOR_NAME);

        // Faster telemetry refresh so you can watch tuning live
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Center turret at 0 deg (clear of wires), then press PLAY.");
        telemetry.addLine("Keep hands clear — turret will move automatically.");
        telemetry.update();
    }

    @Override
    public void start() {
        // Sets the initial heading to zero
        zeroTicks = encoder.getCurrentPosition();
        lastTicks = zeroTicks;
        lastAngleDeg = 0;

        // Initializes all the things when play is prssed
        long now = System.nanoTime();
        stateStartNs = now;
        lastLoopNs = now;
        stallStartNs = now;
    }

    @Override
    public void loop() {
        // Calculates loop time
        long now = System.nanoTime();
        double dt = (now - lastLoopNs) / 1e9;
        lastLoopNs = now;
        if (dt <= 0 || dt > 0.25) dt = 0.02; // Falls back in case of a lag spike

        // Sensor reading
        double rawTicks = encoder.getCurrentPosition();
        double angleDeg = ticksToDeg(rawTicks - zeroTicks, estRatio);
        double rawVel = (angleDeg - lastAngleDeg) / dt;
        // Exponential moving average: 70% old velocity + 30% new reading to reduce jitter
        velDps = 0.7 * velDps + 0.3 * rawVel;
        lastAngleDeg = angleDeg;
        double power = 0;

        // State Machine
        switch (state) {
            case FIND_HARDSTOP_POS:
                // Gently drive forward until the encoder stops changing for 0.4s (hit stop)
                power = 0.15;
                if (Math.abs(rawTicks - lastTicks) > 2) {
                    stallStartNs = now; // Still moving, reset stall timer
                } else if (secondsSince(stallStartNs, now) > 0.4) {
                    maxTicks = rawTicks; // Save positive stop position
                    stallStartNs = now;
                    state = State.FIND_HARDSTOP_NEG;
                }
                break;

            case FIND_HARDSTOP_NEG:
                // Gently drives backward until stalls on the negative hardstop
                power = -0.15;
                if (Math.abs(rawTicks - lastTicks) > 2) {
                    stallStartNs = now;
                } else if (secondsSince(stallStartNs, now) > 0.4) {
                    minTicks = rawTicks; // Save negative stop position
                    double totalTicks = Math.abs(maxTicks - minTicks);

                    // Compute gear ratio from total measured ticks to known sweep angle
                    if (totalTicks > 100) {
                        estRatio = (totalTicks / TurretConfig.encoderTicksPerRev) * (360.0 / KNOWN_TOTAL_SWEEP_DEG);
                        // Re-center zero halfway between the two hardstops.
                        zeroTicks = (maxTicks + minTicks) / 2.0;
                    }
                    stateStartNs = now;
                    state = State.FIND_KS;
                }
                break;

            case FIND_KS:
                // Apply current kS power continuously
                power = kS;

                // Once the turret moves at least KS_MOVE_THRESHOLD_TICKS, we found breakaway friction
                if (Math.abs(rawTicks - zeroTicks) >= KS_MOVE_THRESHOLD_TICKS) {
                    // Add a small margin so kS reliably overcomes friction, then begin PD tuning
                    kS = Math.min(0.15, kS + 0.005);
                    targetDeg = STEP_TARGET_DEG;
                    maxOvershootDeg = 0;
                    settleCount = 0;
                    stateStartNs = now;
                    state = State.TUNE_PD_MOVE;
                } else if (secondsSince(stateStartNs, now) > 0.15) {
                    // Didn't move after 150ms -> bump kS up and wait again
                    kS += KS_STEP;
                    stateStartNs = now;

                    // Safety abort if power reaches 0.20 with no encoder movement.
                    if (kS > 0.20) {
                        state = State.DONE;
                    }
                }
                break;

            case TUNE_PD_MOVE: {
                // Remaining angle error (positive = need to turn CCW / +).
                double err = targetDeg - angleDeg;

                // Track how far past the target the turret swings (overshoot).
                double overshoot = (targetDeg > 0) ? (angleDeg - targetDeg) : (targetDeg - angleDeg);
                if (overshoot > maxOvershootDeg) maxOvershootDeg = overshoot;

                // Apply PD + static friction feedforward when outside deadband.
                if (Math.abs(err) > TurretConfig.deadbandDeg) {
                    power = kP * err - kD * velDps + Math.copySign(kS, err);
                }

                // Soft travel limit guard to prevent twisting/ripping wires.
                double hard = TurretConfig.turretLimitDeg;
                if ((angleDeg > hard && power > 0) || (angleDeg < -hard && power < 0)) power = 0;

                // Count consecutive loops where error AND speed are both inside tolerance.
                if (Math.abs(err) < TurretConfig.aimToleranceDeg && Math.abs(velDps) < TurretConfig.aimMaxOmegaDeg) {
                    settleCount++;
                } else {
                    settleCount = 0;
                }

                // Advance to evaluation once settled for 8+ loops OR after a 2.0s timeout.
                if (settleCount > 8 || secondsSince(stateStartNs, now) > 2.0) {
                    state = State.TUNE_PD_EVAL;
                }
                break;
            }

            case TUNE_PD_EVAL: {
                double finalErr = Math.abs(targetDeg - angleDeg);
                boolean timedOut = secondsSince(stateStartNs, now) > 2.0;

                // Adjust gains based on the move we just evaluated:
                if (maxOvershootDeg > 3.0) {
                    // Swung too far past target -> increase kD for stronger damping/braking.
                    kD += 0.0004;
                } else if (finalErr > 2.0 || timedOut) {
                    // Stopped short or moved too slowly -> increase kP for more punch.
                    kP += 0.004;
                } else {
                    // Settled cleanly -> slightly soften kP to keep it smooth.
                    kP = Math.max(0.005, kP * 0.98);
                }

                trial++;
                if (trial >= MAX_TUNING_TRIALS) {
                    // Finished all trials -> stop moving.
                    state = State.DONE;
                } else {
                    // Alternate target between 45 deg and 0 deg for the next test move.
                    targetDeg = (trial % 2 == 0) ? STEP_TARGET_DEG : 0.0;
                    maxOvershootDeg = 0;
                    settleCount = 0;
                    stateStartNs = now;
                    state = State.TUNE_PD_MOVE;
                }
                break;
            }

            case DONE:
                // Tuning complete; hold servos off..
                power = 0;
                break;
        }

        // ---- 4. Output to Hardware ----
        lastTicks = rawTicks;
        setServos(clamp(power, -MAX_POWER, MAX_POWER));

        // ---- 5. Driver Station Telemetry ----
        telemetry.addLine("=== TURRET AUTOTUNER ===");
        telemetry.addData("State", state.name());
        telemetry.addData("Trial", "%d / %d", trial, MAX_TUNING_TRIALS);
        telemetry.addData("Angle / Target (deg)", "%.1f / %.1f", angleDeg, targetDeg);
        telemetry.addData("Velocity (deg/s)", "%.1f", velDps);
        telemetry.addData("Last Overshoot (deg)", "%.2f", maxOvershootDeg);
        telemetry.addLine("");
        telemetry.addLine("--- COPY INTO TurretConfig.java ---");
        telemetry.addData("encoderRevsPerTurretRev", "%.4f", estRatio);
        telemetry.addData("kS", "%.4f", kS);
        telemetry.addData("kP", "%.4f", kP);
        telemetry.addData("kD", "%.5f", kD);
        if (state == State.DONE) {
            telemetry.addLine("");
            telemetry.addLine("DONE! Copy the values above into TurretConfig.java.");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        // Always cut power when STOP is pressed.
        setServos(0);
    }

    // ---- Helper Methods ----

    /** Sends power to both CR servos, respecting TurretConfig inversion flags. */
    private void setServos(double p) {
        if (TurretConfig.invertServos) p = -p;
        servo1.setPower(p);
        servo2.setPower(TurretConfig.servo2Inverted ? -p : p);
    }

    /** Converts raw encoder ticks to turret angle (deg), honoring invertEncoder. */
    private double ticksToDeg(double ticks, double ratio) {
        double deg = ticks / TurretConfig.encoderTicksPerRev * 360.0 / ratio;
        return TurretConfig.invertEncoder ? -deg : deg;
    }

    /** Returns elapsed time in seconds between two System.nanoTime() timestamps. */
    private static double secondsSince(long startNs, long nowNs) {
        return (nowNs - startNs) / 1e9;
    }

    /** Clamps a value v between lo and hi. */
    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}