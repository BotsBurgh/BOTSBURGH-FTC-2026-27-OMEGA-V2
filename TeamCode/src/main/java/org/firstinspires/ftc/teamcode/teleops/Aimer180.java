package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@TeleOp(name = "AimingTuner", group = "tune")
public class Aimer180 extends OpMode {

    // Update to match config in Driver Station
    private static final String SERVO_1_NAME = "aimer1";
    private static final String SERVO_2_NAME = "aimer2";
    private static final String ENCODER_MOTOR_NAME = "intake";

    private CRServo servo1, servo2;
    private DcMotorEx encoderPort;
    private int startTicks = 0;

    @Override
    public void init() {
        servo1 = hardwareMap.get(CRServo.class, SERVO_1_NAME);
        servo2 = hardwareMap.get(CRServo.class, SERVO_2_NAME);
        encoderPort = hardwareMap.get(DcMotorEx.class, ENCODER_MOTOR_NAME);

        //turns off servo power to allow turning by hand
        if (servo1 instanceof ServoImplEx) ((ServoImplEx) servo1).setPwmDisable();
        if (servo2 instanceof ServoImplEx) ((ServoImplEx) servo2).setPwmDisable();

        telemetry.addLine("Line up the aimer, press PLAY, then turn it 180 degrees.");
        telemetry.update();
    }

    @Override
    public void start() {
        startTicks = encoderPort.getCurrentPosition();
    }

    @Override
    public void loop() {
        int ticksTurned = encoderPort.getCurrentPosition() - startTicks;

        telemetry.addData("Approx ticks per 180 degrees", ticksTurned);
        // Just the gear ratio of throughbore I think:
        telemetry.addData("Throughbore encoder revolutions", "%.6f", (Math.abs(ticksTurned) * 2.0) / 8192.0);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (servo1 instanceof ServoImplEx) ((ServoImplEx) servo1).setPwmEnable();
        if (servo2 instanceof ServoImplEx) ((ServoImplEx) servo2).setPwmEnable();
    }
}