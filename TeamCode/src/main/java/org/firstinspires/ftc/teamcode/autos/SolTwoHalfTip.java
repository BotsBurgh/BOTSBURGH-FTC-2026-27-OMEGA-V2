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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveDetector;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class SolTwoHalfTip extends LinearOpMode {

    private Follower follower;
    private Robot robot;
    private intakeServos intakeServos;
    private static final long FEED_MS = 1250;
    private HiveDetector hive;

    private String side;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(32.0966, 8.7635, 180);
    private final Pose garden = poseFactory.of(7.0931, 8.8078, 180);
    private final Pose shoot2 = poseFactory.of(46.3069, 111.3498, 90);
    private final Pose shoot2Control1 = poseFactory.of(26.8999, 96.1343, 0);
    private final Pose shoot2Segment1Heading = poseFactory.of(46.3069, 111.3498, 180);
    private final Pose shoot2Segment3Start = poseFactory.of(46.3069, 111.3498, 53.0513);
    private final Pose shoot2Segment3End = poseFactory.of(46.3069, 111.3498, 90);
    private final Pose flower1 = poseFactory.of(46.3772, 123.2563, 89.662);
    private final Pose goToFlower2 = poseFactory.of(24.6346, 45.9632, -180);
    private final Pose goToFlower2Control1 = poseFactory.of(20.7265, 106.9226, 0);
    private final Pose goToFlower2Control2 = poseFactory.of(40.8616, 34.7964, 0);
    private final Pose goToFlower2Segment1Heading = poseFactory.of(24.6346, 45.9632, 90);
    private final Pose goToFlower2Segment3Start = poseFactory.of(24.6346, 45.9632, -106.8743);
    private final Pose goToFlower2Segment3End = poseFactory.of(24.6346, 45.9632, 180);
    private final Pose flower2Start = poseFactory.of(24.6346, 45.9632, 180);
    private final Pose flower2 = poseFactory.of(19.5546, 46.2564, 180);
    private final Pose slide1 = poseFactory.of(19.653, 52.4339, 180);
    private final Pose shoot3 = poseFactory.of(19.653, 19.0597, 180);
    private final Pose park = poseFactory.of(15.4534, 95.7916, 93.1328);
    private final Pose parkSegment1Heading = poseFactory.of(15.4534, 95.7916, 180);
    public Path garden() {
        return Paths.line(start, garden).linear(start, garden);
    }

    public Path shoot2() {
        return Paths.curve(garden, shoot2Control1, shoot2).heading(Interpolator.piecewise().until(0.1813, Interpolator.constant(shoot2Segment1Heading)).until(0.9244, Interpolator.tangent).until(1, Interpolator.linear(shoot2Segment3Start, shoot2Segment3End)));
    }

    public Path flower1() {
        return Paths.line(shoot2, flower1).tangent();
    }

    public Path goToFlower2() {
        return Paths.curve(flower1, goToFlower2Control1, goToFlower2Control2, goToFlower2).heading(Interpolator.piecewise().until(0.059, Interpolator.constant(goToFlower2Segment1Heading)).until(0.9075, Interpolator.tangent).until(1, Interpolator.linear(goToFlower2Segment3Start, goToFlower2Segment3End)));
    }

    public Path flower2() {
        return Paths.line(flower2Start, flower2).linear(flower2Start, flower2);
    }

    public Path slide1() {
        return Paths.line(flower2, slide1).constant(slide1);
    }

    public Path shoot3() {
        return Paths.line(slide1, shoot3).constant(shoot3);
    }

    public Path park() {
        return Paths.line(shoot3, park).heading(Interpolator.piecewise().until(0.0713, Interpolator.constant(parkSegment1Heading)).until(1, Interpolator.tangent));
    }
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
                robot.commands.intake(),   // waits for aim + flywheel at speed, then transfer on
                waitMs(250),
                robot.commands.stopShoot()
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shootVolley(0),
                follow(follower, garden()),
                follow(follower, shoot2()),
                follow(follower, flower1()),
                follow(follower, goToFlower2()),
                follow(follower, flower2()),
                follow(follower, slide1()),
                follow(follower, shoot3()),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            telemetry.update();
        }
    }


}
