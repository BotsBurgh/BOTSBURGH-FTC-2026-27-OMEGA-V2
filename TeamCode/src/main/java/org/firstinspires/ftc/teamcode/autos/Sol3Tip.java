package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;

@Autonomous(name = "Sol3Tip", group = "Autonomous")
public class Sol3Tip extends LinearOpMode {

    private Follower follower;
    private Robot robot;
    private intakeServos intakeServos;
    private static final long FEED_MS = 1250;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(32.0909, 7.6636, 90);
    private final Pose goToFlower1 = poseFactory.of(25.775, 47.923, 180);
    private final Pose goToFlower1Control1 = poseFactory.of(58.133, 27.715, 0);
    private final Pose goToFlower1Segment1Heading = poseFactory.of(25.775, 47.923, 90);
    private final Pose goToFlower1Segment3Start = poseFactory.of(25.775, 47.923, 146.0793);
    private final Pose goToFlower1Segment3End = poseFactory.of(25.775, 47.923, 180);
    private final Pose flower1 = poseFactory.of(15.7167, 47.285, 180);
    private final Pose shoot2 = poseFactory.of(47.4509, 120.1785, 90);
    private final Pose shoot2Control1 = poseFactory.of(47.7505, 44.1626, 0);
    private final Pose shoot2Control2 = poseFactory.of(32.4256, 128.0537, 0);
    private final Pose shoot2Control3 = poseFactory.of(29.1127, 106.33, 0);
    private final Pose shoot2Segment1Heading = poseFactory.of(47.4509, 120.1785, 180);
    private final Pose shoot2Segment3Start = poseFactory.of(47.4509, 120.1785, 30.4152);
    private final Pose shoot2Segment3End = poseFactory.of(47.4509, 120.1785, 90);
    private final Pose flower3 = poseFactory.of(47.5106, 124.4162, 89.1936);
    private final Pose slide1 = poseFactory.of(53.9203, 124.5728, 90);
    private final Pose alliancePickUp = poseFactory.of(32.5195, 70.196, -180);
    private final Pose alliancePickUpControl1 = poseFactory.of(41.9576, 128.8429, 0);
    private final Pose alliancePickUpSegment1Heading = poseFactory.of(32.5195, 70.196, 90);
    private final Pose alliancePickUpSegment3Start = poseFactory.of(32.5195, 70.196, -99.7451);
    private final Pose alliancePickUpSegment3End = poseFactory.of(32.5195, 70.196, 180);
    private final Pose intakeAlliance = poseFactory.of(8.4568, 70.4176, 179.4724);
    private final Pose goToGarden = poseFactory.of(23.317, 11.1211, -180);
    private final Pose goToGardenControl1 = poseFactory.of(59.4906, 37.449, 0);
    private final Pose goToGardenSegment1Heading = poseFactory.of(23.317, 11.1211, 180);
    private final Pose goToGardenSegment3Start = poseFactory.of(23.317, 11.1211, -135.3503);
    private final Pose goToGardenSegment3End = poseFactory.of(23.317, 11.1211, 180);
    private final Pose garden = poseFactory.of(8.0326, 7.5425, 180);
    private final Pose gardenControl1 = poseFactory.of(21.7523, 7.6386, 0);
    private final Pose gardenSegment1Target = poseFactory.of(0, 0, 0);
    private final Pose gardenSegment2Heading = poseFactory.of(8.0326, 7.5425, 180);
    private final Pose shoot4 = poseFactory.of(28.346, 8.0753, -178.4975);

    private Command shootVolley(double trim) {
        return sequential(
                instant(() -> robot.shooter.setTrim(trim)),
                robot.commands.shoot(),
                waitMs(FEED_MS),
                robot.commands.stopShoot()
        );
    }

    private Command intake() {
        return sequential(
                robot.commands.intake()

        );
    }
    private Command stopIntake() {
        return sequential(
                robot.commands.stopIntake()
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shootVolley(0),
                instant(() -> robot.toggleFlowerArm()),
                follow(follower, goToFlower1()),
                intake(),
                follow(follower, flower1()),
                stopIntake(),
                follow(follower, shoot2()),
                shootVolley(0),
                intake(),
                follow(follower, flower3()),
                follow(follower, slide1()),
                stopIntake(),
                shootVolley(0),
                follow(follower, alliancePickUp()),
                intake(),
                follow(follower, intakeAlliance()),
                stopIntake(),
                follow(follower, goToGarden()),
                shootVolley(0),
                intake(),
                follow(follower, garden()),
                follow(follower, shoot4()),
                stopIntake()
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        robot = new Robot(hardwareMap, start);   // creates the follower, shooter, commands, etc.
        follower = robot.follower;

        boolean started = false;

        try {
            waitForStart();
            if (isStopRequested()) return;

            schedule(autoRoutine());   // after robot exists, since it builds robot.commands
            started = true;

            while (opModeIsActive()) {
                robot.update();
                Scheduler.execute();

                Pose p = robot.getPose();
                PoseStorage.save(p);

                telemetry.addData("x", "%.1f", p.x());
                telemetry.addData("y", "%.1f", p.y());
                telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p.heading()));
                if (follower.currentPath() != null) {
                    telemetry.addData("Path #", follower.pathIndex());
                    telemetry.addData("Dist left", "%.1f", follower.distanceToEndpoint());
                }
                telemetry.update();
            }
        } finally {
            if (started) {
                PoseStorage.save(robot.getPose());   // final pose, even if stopped mid-path
            }
            robot.stop();
        }
    }

    public Path goToFlower1() {
        return Paths.curve(start, goToFlower1Control1, goToFlower1).heading(Interpolator.piecewise().until(0.1824, Interpolator.constant(goToFlower1Segment1Heading)).until(0.9432, Interpolator.tangent).until(1, Interpolator.linear(goToFlower1Segment3Start, goToFlower1Segment3End)));
    }

    public Path flower1() {
        return Paths.line(goToFlower1, flower1).constant(flower1);
    }

    public Path shoot2() {
        return Paths.curve(flower1, shoot2Control1, shoot2Control2, shoot2Control3, shoot2).heading(Interpolator.piecewise().until(0.1122, Interpolator.constant(shoot2Segment1Heading)).until(0.9104, Interpolator.tangent).until(1, Interpolator.linear(shoot2Segment3Start, shoot2Segment3End)));
    }

    public Path flower3() {
        return Paths.line(shoot2, flower3).tangent();
    }

    public Path slide1() {
        return Paths.line(flower3, slide1).constant(slide1);
    }

    public Path alliancePickUp() {
        return Paths.curve(slide1, alliancePickUpControl1, alliancePickUp).heading(Interpolator.piecewise().until(0.0796, Interpolator.constant(alliancePickUpSegment1Heading)).until(0.9108, Interpolator.tangent).until(1, Interpolator.linear(alliancePickUpSegment3Start, alliancePickUpSegment3End)));
    }

    public Path intakeAlliance() {
        return Paths.line(alliancePickUp, intakeAlliance).tangent();
    }

    public Path goToGarden() {
        return Paths.curve(intakeAlliance, goToGardenControl1, goToGarden).heading(Interpolator.piecewise().until(0.0559, Interpolator.constant(goToGardenSegment1Heading)).until(0.8912, Interpolator.tangent).until(1, Interpolator.linear(goToGardenSegment3Start, goToGardenSegment3End)));
    }

    public Path garden() {
        return Paths.curve(goToGarden, gardenControl1, garden).heading(Interpolator.piecewise().until(0.1602, Interpolator.facingPoint(gardenSegment1Target)).until(1, Interpolator.constant(gardenSegment2Heading)));
    }

    public Path shoot4() {
        return Paths.line(garden, shoot4).reverseTangent();
    }
}