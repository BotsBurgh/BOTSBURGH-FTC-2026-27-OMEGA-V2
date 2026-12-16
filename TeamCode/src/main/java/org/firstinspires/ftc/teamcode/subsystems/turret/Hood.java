package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
public class Hood {
    public static String servoName = "hood";
    public static double defaultPos = 0.3;
    public static double minPos = 0.0, maxPos = 1.0;

    private static double savedPos = Double.NaN;   // survives auto -> teleop

    private final Servo servo;
    private double pos, applied = Double.NaN;

    public Hood(HardwareMap hw) {
        servo = hw.get(Servo.class, servoName);
        pos = Double.isNaN(savedPos) ? defaultPos : savedPos;
        write();
    }

    public void set(double p) {
        pos = Math.max(minPos, Math.min(maxPos, p));
        savedPos = pos;
        write();
    }

    private void write() {
        if (pos != applied) { servo.setPosition(pos); applied = pos; }
    }

    public double get() { return pos; }
}