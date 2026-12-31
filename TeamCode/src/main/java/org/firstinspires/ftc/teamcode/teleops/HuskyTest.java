package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "HuskyTest", group = "testerboiii")
public class HuskyTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        HuskyLens husky = hardwareMap.get(HuskyLens.class, "huskylens");
        husky.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        telemetry.addData("Connected", husky.knock());
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            HuskyLens.Block[] blocks = husky.blocks();
            telemetry.addData("Tags seen", blocks == null ? 0 : blocks.length);
            if (blocks != null) {
                for (HuskyLens.Block b : blocks) {
                    telemetry.addData("id " + b.id, "x=%d y=%d w=%d h=%d", b.x, b.y, b.width, b.height);
                }
            }
            telemetry.update();
        }
    }
}