package org.firstinspires.ftc.teamcode.TeleOP;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER;
import android.util.Size;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.RotatedRect;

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
import org.opencv.core.Scalar;

import java.util.List;

@TeleOp
public class MecCode extends OpMode {

    // --- 2D CELL GEOMETRY (Inches & Degrees) ---
    private static final double CELL_FACE_WIDTH = 24.0;   // Full opening width (inches)
    private static final double ELEMENT_RADIUS = 1.75;    // Ball radius padding (inches)
    private double activeCellFacingDeg = 0.0;            // Direction the Hive opening faces on the field

    // --- VELOCITY-COMPENSATED LOCK-ON CONSTANTS ---
    private static final double LOOKAHEAD_SEC = 0.10;   // 100ms lookahead
    private static final double HEADING_KP = 0.012;     // Smooth turn speed (was 0.035 - way too fast)
    private static final double HEADING_KD = 0.006;     // Strong damping to stop snapping/oscillation


    public DcMotor frontLeft, bl, fr, br;
    public DcMotorEx ShooterMotor;
    public DcMotor IntakeMotor;
    private VisionPortal visionPortal;
    private ColorBlobLocatorProcessor pollenLocator;
public WebcamName webcam1;
    public CRServo windmill;
    // 1. Update these 3 constants at the top of your class:

    public Servo Blocker, Stinger;
    public GoBildaPinpointDriver pinpoint = null;


    private final PoseFactory poseFactory = PoseFactory.radians();
    private Follower follower;
    private Boolean lastLineOfSight = null;

    public int ShooterTargetRPM = 2700;
    public int ShooterMinimumRPM = ShooterTargetRPM - 80;
    public double LAUNCHER_TARGET_VELOCITY = 1272;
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

        ColorRange strictYellow = new ColorRange(
                ColorSpace.YCrCb,
                new Scalar(100, 130, 0),    // Min: bright, warm, low-blue
                new Scalar(255, 210, 85)    // Max: pure saturated yellow
        );

        pollenLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(strictYellow)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.ALL_FLATTENED_HIERARCHY) // Includes holes inside blobs!
                .setRoi(ImageRegion.asImageCoordinates(0, 240, 640, 480)) // Bottom half of camera view
                .setBlurSize(5)
                .build();

    }

    @Override
    public void loop() {
        follower.update();

        boolean pollenDetected = false;
        double closestPollenX = 320.0;
        double largestBlobArea = 0;

        List<ColorBlobLocatorProcessor.Blob> blobs = pollenLocator.getBlobs();

        for (ColorBlobLocatorProcessor.Blob outer : blobs) {
            RotatedRect outerBox = outer.getBoxFit();
            double outerArea = outerBox.size.width * outerBox.size.height;
            double aspectRatio = Math.max(outerBox.size.width, outerBox.size.height)
                    / Math.max(1.0, Math.min(outerBox.size.width, outerBox.size.height));

            // Only check large, roughly round yellow shapes as potential Pollen balls
            if (outerArea >= 1200 && aspectRatio < 1.8) {
                int holeCount = 0;
                org.opencv.core.Rect bounds = outerBox.boundingRect();

                // Count smaller contours (wiffle holes) located inside this yellow ball
                for (ColorBlobLocatorProcessor.Blob inner : blobs) {
                    if (inner == outer) continue;
                    RotatedRect innerBox = inner.getBoxFit();
                    double innerArea = innerBox.size.width * innerBox.size.height;

                    if (innerArea >= 15 && innerArea < (outerArea * 0.25)
                            && bounds.contains(innerBox.center)) {
                        holeCount++;
                    }
                }

                // Require at least 2 wiffle holes inside the yellow blob
                if (holeCount >= 2 && outerArea > largestBlobArea) {
                    largestBlobArea = outerArea;
                    closestPollenX = outerBox.center.x;
                    pollenDetected = true;
                }
            }
        }



        double turn = gamepad1.right_stick_x;
        double powerst = gamepad1.left_stick_x;
        double power = -gamepad1.left_stick_y;




        if (gamepad1.guideWasPressed()) {
            headlessMode = !headlessMode;
            // Set "forward" to whichever way the robot is facing right when you toggle it on
            headlessOffsetRad = follower.pose().heading();
        }

        if (headlessMode) {
            // Angle relative to the driver's forward direction
            double relativeHeading = follower.pose().heading() - headlessOffsetRad;
            double rotX = powerst * Math.cos(-relativeHeading) - power * Math.sin(-relativeHeading);
            double rotY = powerst * Math.sin(-relativeHeading) + power * Math.cos(-relativeHeading);
            powerst = rotX;
            power = rotY;
        }


        double head = Math.toDegrees(follower.pose().heading());


// 2. Replace your lock-on block in loop() with this (NO follower.manual!):
        double x = follower.pose().x();
        double y = follower.pose().y();
        double headingRad = follower.pose().heading();

        boolean inLineOfSight = hasHiveLineOfSight(x, y, headingRad, autoinfo.hiveX, autoinfo.hiveY);

        double vx = follower.velocity().vx;
        double vy = follower.velocity().vy;
        double omega = follower.velocity().omega;

        double futureX = x + (vx * LOOKAHEAD_SEC);
        double futureY = y + (vy * LOOKAHEAD_SEC);

// Target heading so the BACK of the robot points at the Hive
        double targetHeadingRad = Math.atan2(autoinfo.hiveY - futureY, autoinfo.hiveX - futureX) + Math.PI;

        if (Math.abs(turn) < 0.05 && gamepad1.left_bumper) {
            double headingErrorRad = Math.atan2(
                    Math.sin(targetHeadingRad - headingRad),
                    Math.cos(targetHeadingRad - headingRad)
            );
            double headingErrorDeg = Math.toDegrees(headingErrorRad);
            double omegaDegPerSec = Math.toDegrees(omega);

            // Negated (-) so positive counter-clockwise error produces counter-clockwise motor turn
            double lockOnTurn = -((headingErrorDeg * HEADING_KP) - (omegaDegPerSec * HEADING_KD));

            turn = Math.max(-0.75, Math.min(0.75, lockOnTurn)); // Cap max auto-turn speed at 75%
        }

        if (Math.abs(turn) < 0.05 && !gamepad1.left_bumper && pollenDetected) {
            if (closestPollenX < 140) {         // Pollen near LEFT edge -> nudge left
                turn = -0.16;
            } else if (closestPollenX > 500) {  // Pollen near RIGHT edge -> nudge right
                turn = 0.16;
            }
        }


        double slow = 1.0 - gamepad1.right_trigger;
        frontLeft.setPower((power + powerst + turn) * slow);
        bl.setPower((power - powerst + turn) * slow);
        fr.setPower((power - powerst - turn) * slow);
        br.setPower((power + powerst - turn) * slow);




        if (gamepad1.a) {
            IntakeMotor.setPower(1);
        } else if (gamepad1.y) {
            IntakeMotor.setPower(-1);
        } else if (pollenDetected) {
            IntakeMotor.setPower(1);
        } else {
            IntakeMotor.setPower(0);
        }





        if (gamepad2.circleWasPressed()) {
            ShooterTargetRPM += 30;
        } else if (gamepad2.squareWasPressed()) {
            ShooterTargetRPM -= 30;
        }

        ShooterMinimumRPM = ShooterTargetRPM - 80;
        LAUNCHER_TARGET_VELOCITY = (ShooterTargetRPM / 60.0) * 28.0;
        LAUNCHER_MIN_VELOCITY = (ShooterMinimumRPM / 60.0) * 28.0;

        if (gamepad2.right_bumper) {
            ShooterMotor.setVelocity(LAUNCHER_MIN_VELOCITY + 50);
            gamepad2.rumble(1000);
        } else {
            ShooterMotor.setVelocity(0);
            windmill.setPower(0);
        }

        double currentVelocity = ShooterMotor.getVelocity();
        if (gamepad2.right_bumper && currentVelocity >= LAUNCHER_MIN_VELOCITY && currentVelocity <= LAUNCHER_TARGET_VELOCITY) {
            windmill.setPower(1);
        } else if (gamepad1.square){
            windmill.setPower(1);
        } else {
            windmill.setPower(0);
        }


        if (gamepad2.dpadUpWasPressed()) {
            BlockerDown = !BlockerDown;
        }
        if (gamepad1.dpadUpWasPressed()) {
            StingerDown = !StingerDown;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            FLOWER -= 0.01;
        }
        if (gamepad1.dpadRightWasPressed()) {
            FLOWER += 0.01;
        }

        Blocker.setPosition(BlockerDown ? 0.0 : 0.43);
        Stinger.setPosition(StingerDown ? FLOWER : 0.83);

        if (gamepad1.bWasPressed()) {
            activeCellFacingDeg = (activeCellFacingDeg + 90.0) % 360.0;
        }

        if (lastLineOfSight == null || inLineOfSight != lastLineOfSight) {
            lastLineOfSight = inLineOfSight;
            if (inLineOfSight) {
                gamepad1.setLedColor(0.0, 1.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
            } else {
                gamepad1.setLedColor(1.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
            }
        }

        telemetry.addData("MinimumShootSpeed", LAUNCHER_MIN_VELOCITY);
        telemetry.addData("Pollen X", closestPollenX);
        telemetry.addData("In Line Of Sight", inLineOfSight);
        telemetry.addData("Cell Facing Deg (Press B)", activeCellFacingDeg);
        telemetry.addData("Robot X, Y", "%.1f, %.1f", x, y);
        telemetry.addData("Hive X, Y", "%.1f, %.1f", autoinfo.hiveX, autoinfo.hiveY);
        telemetry.addData("FLOWER", FLOWER);
        telemetry.addData("STINGER", StingerDown);
        telemetry.addData("Right Trigger", gamepad1.right_trigger);
        telemetry.addData("Left Trigger", gamepad1.left_trigger);
        telemetry.addData("TargetShootSpeed", LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("ActualShootSpeed", currentVelocity);
        telemetry.addData("turn", turn);
        telemetry.addData("Blocker position", Blocker.getPosition());
        telemetry.addData("Stinger position", Stinger.getPosition());
        telemetry.update();
    }


    private boolean hasHiveLineOfSight(double rx, double ry, double robotHeadingRad, double hx, double hy) {
        double yawRad = Math.toRadians(activeCellFacingDeg);

        // Outward normal of the Hive opening
        double normX = Math.cos(yawRad);
        double normY = Math.sin(yawRad);

        double toRobotX = rx - hx;
        double toRobotY = ry - hy;

        // 1. Robot must be in front of the Hive opening
        double forwardDist = (toRobotX * normX) + (toRobotY * normY);
        if (forwardDist <= 0.0) {
            return false;
        }

        // 2. Exact ray coming out of the BACK of the robot
        double shooterHeadingRad = robotHeadingRad + Math.PI;
        double rayDirX = Math.cos(shooterHeadingRad);
        double rayDirY = Math.sin(shooterHeadingRad);

        // Must be aimed toward the Hive opening plane
        double approachRate = (rayDirX * normX) + (rayDirY * normY);
        if (approachRate >= 0.0) {
            return false;
        }

        // 3. Exact 2D intersection point on the Hive opening plane
        double distToPlane = -forwardDist / approachRate;
        double hitX = rx + (rayDirX * distToPlane);
        double hitY = ry + (rayDirY * distToPlane);

        // 4. Verify the shot clears the opening's edges (narrower far away, wider up close)
        double tangentX = -normY;
        double tangentY =  normX;
        double hitOffsetFromCenter = Math.abs(((hitX - hx) * tangentX) + ((hitY - hy) * tangentY));

        double halfClearWidth = (CELL_FACE_WIDTH / 2.0) - ELEMENT_RADIUS;
        return hitOffsetFromCenter <= halfClearWidth;
    }
    @Override
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

}
