package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;
import static com.pedropathing.ivy.commands.Commands.instant;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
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

    private final Pose start = poseFactory.of(6.2744, 11.315, 270);
    private final Pose garden = poseFactory.of(6.2744, 8.0838, 270);
    private final Pose shoot2 = poseFactory.of(32.0163, 124.0524, 0);
    private final Pose shoot2Control1 = poseFactory.of(28.0178, 13.7039, 0);
    private final Pose shoot2Control2 = poseFactory.of(40.2443, 79.1386, 0);
    private final Pose shoot2Segment1Heading = poseFactory.of(32.0163, 124.0524, 270);
    private final Pose shoot2Segment2Start = poseFactory.of(32.0163, 124.0524, 270);
    private final Pose shoot2Segment2End = poseFactory.of(32.0163, 124.0524, 90);
    private final Pose shoot2Segment3Heading = poseFactory.of(32.0163, 124.0524, 90);
    private final Pose shoot2Segment4Start = poseFactory.of(32.0163, 124.0524, 90);
    private final Pose shoot2Segment4End = poseFactory.of(32.0163, 124.0524, 0);
    private final Pose flower1Start = poseFactory.of(32.0163, 124.0524, 0);
    private final Pose flower1 = poseFactory.of(46.6723, 124.5758, 90);
    private final Pose flower1Control1 = poseFactory.of(44.1807, 116.8156, 0);
    private final Pose alliance = poseFactory.of(8.1131, 85.3187, -90);
    private final Pose allianceSegment1Heading = poseFactory.of(8.1131, 85.3187, 90);
    private final Pose allianceSegment2Start = poseFactory.of(8.1131, 85.3187, 90);
    private final Pose allianceSegment2End = poseFactory.of(8.1131, 85.3187, 270);
    private final Pose allianceSegment3Heading = poseFactory.of(8.1131, 85.3187, 270);
    private final Pose allianceintake = poseFactory.of(6.7173, 78.1652, 270);
    private final Pose shoot3 = poseFactory.of(31.6674, 7.5025, -180);
    private final Pose shoot3Control1 = poseFactory.of(39.8161, 123.8851, 0);
    private final Pose shoot3Segment1Heading = poseFactory.of(31.6674, 7.5025, -90);
    private final Pose shoot3Segment2Start = poseFactory.of(31.6674, 7.5025, -90);
    private final Pose shoot3Segment2End = poseFactory.of(31.6674, 7.5025, 180);
    private final Pose angleflower2 = poseFactory.of(17.8838, 46.5851, 180);
    private final Pose flower2 = poseFactory.of(14.7432, 46.5851, 180);
    private final Pose shoot4 = poseFactory.of(25.2118, 10.2941, 90);
    private final Pose shoot4Segment1Heading = poseFactory.of(25.2118, 10.2941, 180);
    private final Pose shoot4Segment2Start = poseFactory.of(25.2118, 10.2941, 180);
    private final Pose shoot4Segment2End = poseFactory.of(25.2118, 10.2941, 90);
    private final Pose pushpark = poseFactory.of(7.7642, 91.4254, 90);
    private final Pose pushparkControl1 = poseFactory.of(15.2815, 41.3968, 0);
    private final Pose pushparkSegment2Start = poseFactory.of(7.7642, 91.4254, 99.5965);
    private final Pose pushparkSegment2End = poseFactory.of(7.7642, 91.4254, 90);

    public Path garden() {
        return Paths.line(start, garden).linear(start, garden);
    }

    public Path shoot2() {
        return Paths.curve(garden, shoot2Control1, shoot2Control2, shoot2).heading(Interpolator.piecewise().until(0.0812, Interpolator.constant(shoot2Segment1Heading)).until(0.3052, Interpolator.linear(shoot2Segment2Start, shoot2Segment2End)).until(0.943, Interpolator.constant(shoot2Segment3Heading)).until(1, Interpolator.linear(shoot2Segment4Start, shoot2Segment4End)));
    }

    public Path flower1() {
        return Paths.curve(flower1Start, flower1Control1, flower1).linear(flower1Start, flower1);
    }

    public Path alliance() {
        return Paths.line(flower1, alliance).heading(Interpolator.piecewise().until(0.1071, Interpolator.constant(allianceSegment1Heading)).until(0.3539, Interpolator.linear(allianceSegment2Start, allianceSegment2End)).until(1, Interpolator.constant(allianceSegment3Heading)));
    }

    public Path allianceintake() {
        return Paths.line(alliance, allianceintake).constant(allianceintake);
    }

    public Path shoot3() {
        return Paths.curve(allianceintake, shoot3Control1, shoot3).heading(Interpolator.piecewise().until(0.3214, Interpolator.constant(shoot3Segment1Heading)).until(1, Interpolator.linear(shoot3Segment2Start, shoot3Segment2End)));
    }

    public Path angleflower2() {
        return Paths.line(shoot3, angleflower2).constant(angleflower2);
    }

    public Path flower2() {
        return Paths.line(angleflower2, flower2).tangent();
    }

    public Path shoot4() {
        return Paths.line(flower2, shoot4).heading(Interpolator.piecewise().until(0.2403, Interpolator.constant(shoot4Segment1Heading)).until(1, Interpolator.linear(shoot4Segment2Start, shoot4Segment2End)));
    }

    public Path pushpark() {
        return Paths.curve(shoot4, pushparkControl1, pushpark).heading(Interpolator.piecewise().until(0.8019, Interpolator.tangent).until(1, Interpolator.linear(pushparkSegment2Start, pushparkSegment2End)));
    }

    private Command shootVolley(double trim) {
        return sequential(
                instant(() -> robot.shooter.setTrim(trim)),
                robot.commands.shoot(),
                waitMs(FEED_MS),
                robot.commands.stopShoot()
        );
    }
    private Command shootVolley() {
        return sequential(
                instant(() -> robot.shooter.setTrim(0)),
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
//    public static Command setMaxPower(Follower f, double power) {
//        return instant(() -> f.setMaxPower(power));
//    }
//
//    /** Follow a path at reduced speed, then go back to full speed. */
//    public static Command slowFollow(Follower f, Path path, double maxPower) {
//        return sequential(
//                setMaxPower(f, maxPower),
//                follow(f, path),
//                setMaxPower(f, 1.0)
//        );
//    }
//
//    /** Same, with the default of 40% power. */
//    public static Command slowFollow(Follower f, Path path) {
//        return slowFollow(f, path, 0.4);
//    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shootVolley(),
                intake(),
                follow(follower, garden()),
                stopIntake(),
                follow(follower, shoot2()),
                shootVolley(),
                instant(() -> robot.toggleFlowerArm()),
                intake(),
                follow(follower, flower1()),
                shootVolley(),
                stopIntake(),
                parallel(follow(follower, alliance()),intake(), instant(() -> robot.toggleFlowerArm())),
                follow(follower, allianceintake()),
                stopIntake(),
                follow(follower, shoot3()),
                shootVolley(),
                parallel(follow(follower, angleflower2()),intake(), instant(() -> robot.toggleFlowerArm())),
                follow(follower, flower2()),
                follow(follower, shoot4()),
                stopIntake(),
                shootVolley(),
                instant(() -> robot.toggleFlowerArm()),
                follow(follower, pushpark())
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

}