package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
public class Hood {
    public static String servoName = "hood";
    public static double defaultPos = 0.1;
    public static double minPos = 0.0, maxPos = 0.45;

    private static double savedPos = Double.NaN;   // survives auto -> teleop

    private final Servo servo;
    private double pos, applied = Double.NaN;

    public Hood(HardwareMap hw) {
        servo = hw.get(Servo.class, servoName);
        pos = Double.isNaN(savedPos) ? defaultPos : savedPos;
        write();
    }

    private double lastPos = Double.NaN;
    private long changedAtNs = 0;

    public void set(double p) {
        p = Math.max(minPos, Math.min(maxPos, p));
        pos = p;
        if (Double.isNaN(lastPos) || Math.abs(p - lastPos) > 0.003) {
            servo.setPosition(p);
            lastPos = p;
            changedAtNs = System.nanoTime();
        }
    }

    public boolean isSettled(double seconds) {
        return (System.nanoTime() - changedAtNs) / 1e9 >= seconds;
    }

    private void write() {
        if (pos != applied) { servo.setPosition(pos); applied = pos; }
    }

    public double get() { return pos; }
}