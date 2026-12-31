package org.firstinspires.ftc.teamcode.TeleOP;

import android.graphics.Canvas;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.teamcode.PedroSetup.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Pedro Pollen Chaser", group = "Vision")
public class PedroPollenChaser extends LinearOpMode {

    // --- REAR CAMERA DIRECTION & SPEED TUNING ---
    // Changed to 0.0 so the robot drives TOWARD the ball seen by the rear camera
    private static final double DRIVE_DIRECTION_OFFSET = 0.0;
    // If the robot turns AWAY from the ball instead of pointing at it, flip this to -1.0
    private static final double TURN_DIRECTION_SIGN    = 1.0;

    private static final double MIN_CREEP_LOOKAHEAD_IN = 0.65;
    private static final double MAX_CREEP_LOOKAHEAD_IN = 1.35;
    private static final double MAX_TURN_STEP_RAD      = Math.toRadians(6.0);
    private static final double STOP_DIAMETER_PX       = 195.0;

    // --- CAMERA & FILTERING TUNING ---
    private static final double IMAGE_WIDTH_PX         = 640.0;
    private static final double IMAGE_CENTER_X         = IMAGE_WIDTH_PX / 2.0;
    private static final double CAMERA_HFOV_RAD        = Math.toRadians(60.0);
    private static final double POINT_GAIN             = 0.65;
    private static final double SMOOTHING_ALPHA        = 0.25;
    private static final double LOST_TIMEOUT_SEC       = 0.35;

    // --- HOLE-VERIFICATION TUNING ---
    private static final double HOLE_CHECK_MIN_DIAM_PX = 45.0;
    private static final int    MIN_REQUIRED_HOLES     = 2;

    private Follower follower;
    private PollenHoleProcessor pollenProcessor;
    private VisionPortal visionPortal;

    private double smoothedAngleErrorRad = 0.0;
    private double smoothedDiameterPx    = 0.0;
    private int    lastDetectedHoles     = 0;
    private boolean hasFilteredTarget    = false;
    private final ElapsedTime lostTimer  = new ElapsedTime();

    private static class PollenTarget {
        final double centerX;
        final double diameterPx;
        final int holeCount;

        PollenTarget(double centerX, double diameterPx, int holeCount) {
            this.centerX = centerX;
            this.diameterPx = diameterPx;
            this.holeCount = holeCount;
        }
    }

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(72, 72, 0));

        pollenProcessor = new PollenHoleProcessor();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .enableLiveView(false)
                .addProcessor(pollenProcessor)
                .build();

        while (!isStarted() && !isStopRequested()) {
            PollenTarget preview = pollenProcessor.getBestTarget();
            telemetry.addLine("Ready: BIOBUZZ Pollen Chaser (Rear Camera)");
            telemetry.addData("Pollen Visible", preview != null);
            if (preview != null) {
                telemetry.addData("Diameter (px)", "%.1f", preview.diameterPx);
                telemetry.addData("Internal Holes Counted", preview.holeCount);
            }
            telemetry.update();
            sleep(20);
        }

        waitForStart();
        lostTimer.reset();

        while (opModeIsActive()) {
            follower.update();

            PollenTarget rawTarget = pollenProcessor.getBestTarget();
            Pose current = follower.pose();

            if (rawTarget != null) {
                lostTimer.reset();
                lastDetectedHoles = rawTarget.holeCount;

                double rawAngleErrorRad = TURN_DIRECTION_SIGN
                        * ((IMAGE_CENTER_X - rawTarget.centerX) / IMAGE_WIDTH_PX)
                        * CAMERA_HFOV_RAD * POINT_GAIN;

                if (!hasFilteredTarget) {
                    smoothedAngleErrorRad = rawAngleErrorRad;
                    smoothedDiameterPx = rawTarget.diameterPx;
                    hasFilteredTarget = true;
                } else {
                    smoothedAngleErrorRad += SMOOTHING_ALPHA * (rawAngleErrorRad - smoothedAngleErrorRad);
                    smoothedDiameterPx += SMOOTHING_ALPHA * (rawTarget.diameterPx - smoothedDiameterPx);
                }
            } else if (lostTimer.seconds() > LOST_TIMEOUT_SEC) {
                hasFilteredTarget = false;
            }

            if (hasFilteredTarget) {
                double clampedTurnStep = Math.max(-MAX_TURN_STEP_RAD,
                        Math.min(MAX_TURN_STEP_RAD, smoothedAngleErrorRad));
                double desiredHeading = current.heading() + clampedTurnStep;

                double forwardLookahead = 0.0;
                if (smoothedDiameterPx < STOP_DIAMETER_PX) {
                    double distanceRatio = Math.max(0.0, Math.min(1.0,
                            (STOP_DIAMETER_PX - smoothedDiameterPx) / (STOP_DIAMETER_PX * 0.5)));
                    forwardLookahead = MIN_CREEP_LOOKAHEAD_IN
                            + (MAX_CREEP_LOOKAHEAD_IN - MIN_CREEP_LOOKAHEAD_IN) * distanceRatio;
                }

                double driveAngle = desiredHeading + DRIVE_DIRECTION_OFFSET;
                double targetX = current.x() + forwardLookahead * Math.cos(driveAngle);
                double targetY = current.y() + forwardLookahead * Math.sin(driveAngle);

                follower.hold(new Pose(targetX, targetY, desiredHeading));

                telemetry.addData("Status", (forwardLookahead > 0) ? "Creeping Toward Pollen" : "At Pollen (Holding)");
                telemetry.addData("Holes Verified", lastDetectedHoles);
                telemetry.addData("Angle Error (deg)", "%.1f", Math.toDegrees(smoothedAngleErrorRad));
                telemetry.addData("Diameter (px)", "%.1f / %.1f", smoothedDiameterPx, STOP_DIAMETER_PX);
            } else {
                follower.hold(current);
                telemetry.addData("Status", "Scanning for Perforated Pollen...");
            }

            telemetry.update();
            sleep(20);
        }

        visionPortal.close();
    }

    private static class PollenHoleProcessor implements VisionProcessor {
        private final Mat ycrcb = new Mat();
        private final Mat mask = new Mat();
        private final Mat hierarchy = new Mat();
        private final Mat smallKernel = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(5, 5));

        private final Scalar lowerYellow = new Scalar(45, 118, 0);
        private final Scalar upperYellow = new Scalar(255, 200, 102);

        private volatile PollenTarget bestTarget = null;

        public PollenTarget getBestTarget() {
            return bestTarget;
        }

        @Override
        public void init(int width, int height, CameraCalibration calibration) {}

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            Imgproc.cvtColor(frame, ycrcb, Imgproc.COLOR_RGB2YCrCb);
            Core.inRange(ycrcb, lowerYellow, upperYellow, mask);

            Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, smallKernel);
            Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, smallKernel);

            List<MatOfPoint> contours = new ArrayList<>();
            Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_CCOMP, Imgproc.CHAIN_APPROX_SIMPLE);

            if (contours.isEmpty() || hierarchy.empty()) {
                bestTarget = null;
                return null;
            }

            int[] childHoleCounts = new int[contours.size()];
            for (int i = 0; i < contours.size(); i++) {
                double[] hInfo = hierarchy.get(0, i);
                int parentIdx = (int) hInfo[3];
                if (parentIdx >= 0 && parentIdx < contours.size()) {
                    double holeArea = Imgproc.contourArea(contours.get(i));
                    if (holeArea >= 8.0) {
                        childHoleCounts[parentIdx]++;
                    }
                }
            }

            PollenTarget largestValid = null;

            for (int i = 0; i < contours.size(); i++) {
                double[] hInfo = hierarchy.get(0, i);
                int parentIdx = (int) hInfo[3];
                if (parentIdx != -1) continue;

                MatOfPoint contour = contours.get(i);
                double area = Imgproc.contourArea(contour);
                if (area < 200.0) continue;

                MatOfPoint2f contour2f = new MatOfPoint2f(contour.toArray());
                double perimeter = Imgproc.arcLength(contour2f, true);
                if (perimeter <= 0) {
                    contour2f.release();
                    continue;
                }

                double circularity = (4.0 * Math.PI * area) / (perimeter * perimeter);
                Point center = new Point();
                float[] radius = new float[1];
                Imgproc.minEnclosingCircle(contour2f, center, radius);
                contour2f.release();

                double diameter = radius[0] * 2.0;
                int holes = childHoleCounts[i];

                boolean passesHoleCheck = (diameter >= HOLE_CHECK_MIN_DIAM_PX)

? (holes >= MIN_REQUIRED_HOLES && circularity >= 0.50)
: (circularity >= 0.72);
                if (passesHoleCheck && (largestValid == null || diameter > largestValid.diameterPx)) {
                    largestValid = new PollenTarget(center.x, diameter, holes);
                }
            }
            for (MatOfPoint c : contours) {
                c.release();
            }
            bestTarget = largestValid;
            return null;
        }
        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {}
    }
}