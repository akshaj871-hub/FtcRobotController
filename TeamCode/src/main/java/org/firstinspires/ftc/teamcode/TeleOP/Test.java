package org.firstinspires.ftc.teamcode.TeleOP;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.PedroSetup.Constants;
import org.firstinspires.ftc.teamcode.extras.autoinfo;

@TeleOp
public class Test extends OpMode {

    // --- 2D CELL GEOMETRY (Inches & Degrees) ---
    private static final double CELL_FACE_WIDTH = 24.0;   // Full opening width (inches)
    private static final double ELEMENT_RADIUS = 1.75;    // Ball radius padding (inches)
    private double activeCellFacingDeg = 0.0;            // Direction the Hive opening faces on the field

    // --- VELOCITY-COMPENSATED LOCK-ON CONSTANTS ---
    private static final double LOOKAHEAD_SEC = 0.10;   // 100ms lookahead
    private static final double HEADING_KP = 0.012;     // Smooth turn speed (was 0.035 - way too fast)
    private static final double HEADING_KD = 0.006;     // Strong damping to stop snapping/oscillation

//TEST
    public DcMotor frontLeft, bl, fr, br;
    public DcMotorEx ShooterMotor;
    public DcMotor IntakeMotor;
    public CRServo windmill;
    // 1. Update these 3 constants at the top of your class:

    public Servo Blocker, Stinger;
    public GoBildaPinpointDriver pinpoint = null;


    private final PoseFactory poseFactory = PoseFactory.radians();
    private Follower follower;
    private Boolean lastLineOfSight = null;

    public int ShooterTargetRPM = 2700;
    public int ShooterMinimumRPM = ShooterTargetRPM - 80;
    public double LAUNCHER_TARGET_VELOCITY = 1230;
    public double LAUNCHER_MIN_VELOCITY = 1215;

    private double FLOWER = 0.5;
    private double headlessOffsetRad = 0.0;
    private boolean BlockerDown = false;
    private boolean StingerDown = false;
    private boolean headlessMode = false;
    private boolean OpGuide = false;

    @Override
    public void init() {

        frontLeft = hardwareMap.get(DcMotor.class, "left_front_drive");
        bl = hardwareMap.get(DcMotor.class, "left_back_drive");
        fr = hardwareMap.get(DcMotor.class, "right_front_drive");
        br = hardwareMap.get(DcMotor.class, "right_back_drive");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bl.setDirection(DcMotor.Direction.FORWARD);
        fr.setDirection(DcMotor.Direction.FORWARD);
        br.setDirection(DcMotor.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        ShooterMotor = hardwareMap.get(DcMotorEx.class, "ShooterMotor");
        ShooterMotor.setMode(RUN_USING_ENCODER);
        ShooterMotor.setPIDFCoefficients(RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        IntakeMotor = hardwareMap.get(DcMotor.class, "intake");

        windmill = hardwareMap.get(CRServo.class, "windmill");


        Blocker = hardwareMap.get(Servo.class, "Blocker");
        Stinger = hardwareMap.get(Servo.class, "Stinger");


        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        follower = Constants.create(hardwareMap);
        follower.setPose(poseFactory.of(autoinfo.x, autoinfo.y, autoinfo.heading));
    }

    @Override
    public void loop() {
        follower.update();
        if(gamepad1.rightBumperWasPressed()) {
            follower.hold(new Pose(autoinfo.hiveX, autoinfo.hiveY, follower.pose().heading()));
        }
        if(gamepad1.leftBumperWasPressed()) {
            follower.hold(new Pose(60, 60, follower.pose().heading()));
        }



}}

