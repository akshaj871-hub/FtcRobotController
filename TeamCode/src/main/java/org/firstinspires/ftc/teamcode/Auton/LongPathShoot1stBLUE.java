package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.PedroSetup.Constants;
import org.firstinspires.ftc.teamcode.extras.autoinfo;

@Autonomous(name = "Shoot1stBLUE", group = "Autonomous")
public class LongPathShoot1stBLUE extends LinearOpMode {
    private CRServo windmill;
    private Follower follower;
    private DcMotorEx ShooterMotor;
    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);

    private final Pose start = poseFactory.of(56.2089, 8.4177, -90);
    private final Pose path1 = poseFactory.of(13.1845, 105.7579, -101.9067);
    private final Pose path1Control1 = poseFactory.of(55.6713, 29.461, 0);
    private final Pose path1Control2 = poseFactory.of(1.0019, 47.981, 0);

    // Autonomous routine
    public Command autoRoutine() {
        ShooterMotor = hardwareMap.get(DcMotorEx.class, "ShooterMotor");
        ShooterMotor.setMode(RUN_USING_ENCODER);
        ShooterMotor.setPIDFCoefficients(RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        windmill = hardwareMap.get(CRServo.class, "windmill");
        return sequential(
                instant(() -> ShooterMotor.setVelocity(1272)),
                waitMs(500),
                instant(() -> windmill.setPower(1)),
                waitMs(5000),
                follow(follower, path1()),
                waitMs(500),
                instant(() -> ShooterMotor.setVelocity(0)),
                waitMs(500), instant(() -> windmill.setPower(0))
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Send autonomous starting pose to autoinfo (already mirrored & heading in radians)
        autoinfo.startingPositionX = start.x();
        autoinfo.startingPositionY = start.y();
        autoinfo.startingPositionHeading = Math.toRadians(start.heading());
        autoinfo.hiveX = 85;
        autoinfo.hiveY = 85;

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // Continuously update current/ending pose in autoinfo
            autoinfo.x = follower.pose().x();
            autoinfo.y = follower.pose().y();
            autoinfo.heading = follower.pose().heading();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1).reverseTangent();
    }
}
