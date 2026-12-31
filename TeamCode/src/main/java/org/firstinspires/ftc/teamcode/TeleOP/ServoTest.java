package org.firstinspires.ftc.teamcode.TeleOP;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER;

//import com.pedropathing.follower.Follower;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.hardware.Servo;

import static com.pedropathing.ivy.groups.Groups.sequential;
import org.firstinspires.ftc.teamcode.PedroSetup.Constants;
import org.firstinspires.ftc.teamcode.PedroSetup.Constants;

@TeleOp
public class ServoTest extends OpMode {


    public Servo Blocker;

    @Override
    public void init() {
        Blocker = hardwareMap.get(Servo.class, "Blocker");

    }

    @Override
    public void loop() {

        double position = Blocker.getPosition();


            Blocker.setPosition(0.42);
            waitMs(10000);
            Blocker.setPosition(0);
    }};





