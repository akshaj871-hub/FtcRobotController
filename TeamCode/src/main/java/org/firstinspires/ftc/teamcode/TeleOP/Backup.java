package org.firstinspires.ftc.teamcode.TeleOP;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER;

import com.pedropathing.api.PoseFactory;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.PedroSetup.Constants;

@TeleOp
public class Backup extends OpMode {

    public int ShooterTargetRPM = 2700;
    public int ShooterMinimumRPM = ShooterTargetRPM - 80;

    public int LAUNCHER_TARGET_VELOCITY = 1230;
    public int LAUNCHER_MIN_VELOCITY = 1215;

    public DcMotor frontLeft;
    public DcMotor bl;

    public Servo Stinger;
    public DcMotor fr;
    public DcMotor br;
    public DcMotorEx ShooterMotor;
    public CRServo RightFeeder;
    public CRServo LeftFeeder;
    public DcMotor IntakeMotor;
    public CRServo windmill;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    public Servo Blocker;
    private boolean headlessMode = false;

    private Follower follower;
    public GoBildaPinpointDriver pinpoint = null;

    @Override
    public void init() {

        frontLeft = hardwareMap.get(DcMotor.class, "left_front_drive");
        bl = hardwareMap.get(DcMotor.class, "left_back_drive");
        fr = hardwareMap.get(DcMotor.class, "right_front_drive");
        br = hardwareMap.get(DcMotor.class, "right_back_drive");
        ShooterMotor = hardwareMap.get(DcMotorEx.class, "ShooterMotor");
        IntakeMotor = hardwareMap.get(DcMotor.class, "intake");
        RightFeeder = hardwareMap.get(CRServo.class, "right_intake_servo");
        LeftFeeder = hardwareMap.get(CRServo.class, "left_intake_servo");
        windmill = hardwareMap.get(CRServo.class, "windmill");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ShooterMotor.setMode(RUN_USING_ENCODER);
        ShooterMotor.setPIDFCoefficients(RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        Blocker = hardwareMap.get(Servo.class, "Blocker");
        Stinger = hardwareMap.get(Servo.class, "Stinger");
        follower = Constants.create(hardwareMap);                                                                                                                                                                                                                                                                                                                                                                                                                               //

    }

    @Override
    public void loop() {
        follower.update();



        if (gamepad2.circleWasPressed()) {
            ShooterTargetRPM = ShooterTargetRPM + 30;
        } else if (gamepad2.squareWasPressed()) {
            ShooterTargetRPM = ShooterTargetRPM - 30;
        }



        int ShooterMinimumRPM = ShooterTargetRPM - 80;

        int LAUNCHER_TARGET_VELOCITY = (ShooterTargetRPM / 60) * 28;
        int LAUNCHER_MIN_VELOCITY = (ShooterMinimumRPM / 60) * 28;



        LeftFeeder.setDirection(CRServo.Direction.FORWARD);
        RightFeeder.setDirection(CRServo.Direction.REVERSE);



        double turn = gamepad1.right_stick_x;
        double powerst = gamepad1.left_stick_x;
        double power = -gamepad1.left_stick_y;

        if (gamepad1.guideWasPressed()) {
            headlessMode = !headlessMode;
        }

        if (headlessMode) {
            double botHeading = follower.pose().heading();
            double rotX = powerst * Math.cos(-botHeading) - power * Math.sin(-botHeading);
            double rotY = powerst * Math.sin(-botHeading) + power * Math.cos(-botHeading);

            powerst = rotX;
            power = rotY;
        }

        double head = Math.toDegrees(follower.pose().heading());
        double x = follower.pose().x();
        double y = follower.pose().y();
        double maxP;
        double targetX = 48.5;
        double targetY = 0.0;



        double theta = Math.toDegrees(Math.atan2(targetY - y, targetX - x));

        // Automatically aim whenever the driver isn't manually turning with the right stick
        if (Math.abs(turn) < 0.05 && gamepad1.left_bumper) {
            double error = theta - head;
            while (error > 180) error -= 360;
            while (error < -180) error += 360;

            if (Math.abs(error) > 1.0) {
                double kP = 0.015;
                double minPower = 0.08;
                turn = (-error * kP) - (Math.signum(error) * minPower);
            } else {
                turn = 0;
            }
        }

        double frontLeftPower = 0;
        double frPower = 0;
        double blPower = 0;
        double brPower = 0;


        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bl.setDirection(DcMotor.Direction.FORWARD);
        fr.setDirection(DcMotor.Direction.FORWARD);
        br.setDirection(DcMotor.Direction.REVERSE);






        frontLeftPower = power + powerst + turn;
        blPower = power - powerst + turn;
        frPower = power - powerst - turn;
        brPower = power + powerst - turn;

        double slow = 1 - gamepad1.right_trigger;

        frontLeft.setPower(frontLeftPower * slow);
        bl.setPower(blPower * slow);
        fr.setPower(frPower * slow);
        br.setPower(brPower * slow);

        if (gamepad1.a) {
            IntakeMotor.setPower(1);
        } else if (gamepad1.y){
            IntakeMotor.setPower(-1);
        } else {

            IntakeMotor.setPower(0);
        }




        if (gamepad2.right_bumper) {
            ShooterMotor.setVelocity(LAUNCHER_MIN_VELOCITY+50);
            gamepad2.setLedColor(0, 225, 0, 1000);
            gamepad2.rumble(1000);
        } else {
            ShooterMotor.setVelocity(0);
            windmill.setPower(0);
        }

        if (LAUNCHER_MIN_VELOCITY <= ShooterMotor.getVelocity() && ShooterMotor.getVelocity() <= LAUNCHER_TARGET_VELOCITY && gamepad2.right_bumper) {
            windmill.setPower(1);
        }


        if (gamepad2.dpad_up) {

            Blocker.setPosition(Blocker.getPosition()+0.02);
        }
        if (gamepad2.dpad_down) {

            Blocker.setPosition(Blocker.getPosition()-0.02);
        }

        if (gamepad1.dpad_right) {

            Stinger.setPosition(Stinger.getPosition() + 0.02);
        }


        if (gamepad1.dpad_left) {

            Stinger.setPosition(Stinger.getPosition() - 0.02);
        }


        telemetry.addData("Right Trigger", gamepad1.right_trigger);
        telemetry.addData("Left Trigger", gamepad1.left_trigger);
        telemetry.addData("TargetShootSpeed", LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("ActualShootSpeed", ShooterMotor.getVelocity());
        telemetry.addData("turn", String.valueOf(turn));
        telemetry.addData("Blocker position", Blocker.getPosition());
        telemetry.addData("Stinger position", Stinger.getPosition());
        telemetry.update();
    }
}