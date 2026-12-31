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
import org.firstinspires.ftc.teamcode.extras.autoinfo;
import org.firstinspires.ftc.teamcode.PedroSetup.Constants;

@Autonomous(name = "Shoot2ndRED", group = "Autonomous")
public class FlowerShoot2ndRED extends LinearOpMode {
    public CRServo windmill;
    private Follower follower;
    private DcMotorEx ShooterMotor;
    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);

    private final Pose start = poseFactory.of(85, 8.3543, 90);
    private final Pose point1 = poseFactory.of(132.0369, 36.9174, 175.2568);
    private final Pose point1Control1 = poseFactory.of(84.9042, 40.8282, 0);


    // Autonomous routine
    public Command autoRoutine() {
        ShooterMotor = hardwareMap.get(DcMotorEx.class, "ShooterMotor");
        ShooterMotor.setMode(RUN_USING_ENCODER);
        ShooterMotor.setPIDFCoefficients(RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        windmill = hardwareMap.get(CRServo.class, "windmill");
        return sequential(

                waitMs(7000),
                instant(() -> ShooterMotor.setVelocity(1272)),
                waitMs(500),
                instant(() -> windmill.setPower(1)),
                waitMs(5000),
                follow(follower, path1()),
                waitMs(500),
                instant(() -> ShooterMotor.setVelocity(0)),
                instant(() -> windmill.setPower(0))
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
        autoinfo.hiveX = 59;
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
        return Paths.curve(start, point1Control1, point1).reverseTangent();
    }
}
