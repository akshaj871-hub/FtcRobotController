/*
 * Quantum Koalas - TeleOp C: "V5.1 robot" (Stinger + Blocker, all upgrades done)
 *
 * Robot: StarterBot mecanum base, v4.1 tray, v4.2 ramp + tip, lane wedges (73 mm lane), launcher, windmill,
 *        Gecko intake, Stinger (v5, torque servo "stinger") on the front, Blocker (v5.1, torque servo
 *        "blocker") on the back: two printed arms turned directly by the servo, 10 mm steel bar, printed stops.
 *        This is a POLLEN-ONLY robot: the lane (73 mm) and the flywheel gap (70 mm) are too small for NECTAR.
 *
 * SHOOTING (simplified 11/24 after the tip tests): the 75 degree tip works from every spot at the same speed,
 * so there is ONE speed (SHOOT_RPM = 1372) and no tip / spot selection any more. The Blocker MUST be deployed
 * to shoot: holding FEED deploys it automatically and the windmill waits until it is down.
 *
 *  DRIVER - gamepad 1                          OPERATOR - gamepad 2
 *   Left stick ...... drive / strafe            A ................. launcher ON / OFF
 *   Right stick X ... turn                      Right bumper (hold) FEED: deploys the Blocker if needed, then feeds
 *   Left bumper ..... SLOW on / off                                 (waits for the Blocker and for the wheel speed)
 *   Right trigger ... intake IN                 D-pad up / down ... RPM trim +25 / -25 (only if shots drift)
 *   Left trigger .... intake OUT                Y ................. RPM back to 1372
 *   Y ............... Stinger STOW (82 deg)     Back .............. reset the shot counter
 *   B ............... Stinger FLOWER            X ................. Blocker DEPLOY <-> STOW
 *   A ............... Stinger FLOOR             Left stick up/down  Blocker manual (up = toward STOW)
 *   X ............... Stinger FILTER (keeps nectar out, 51 deg)
 *   D-pad up / down . Stinger +1 / -1 degree from where it is (manual fine-tuning and calibration)
 *
 * Stinger poses (for the D26 middle sleeves, 11/24):
 *   STOW   (82 deg)  start of match, driving near walls, picking up pollen against a wall.
 *   FILTER (51 deg)  open field and around the HIVE: the roller sits with its bottom 80 mm above the floor.
 *                    Pollen (71 mm) rolls under it to the intake; NECTAR (91 mm) hits the free roller and is
 *                    pushed away, so it never gets into the lane and jams (and we never take the opponent's
 *                    nectar, G408). Just drive - do NOT swing the arm to "kick" a nectar (that can count as
 *                    launching / controlling it). Don't ram a nectar that is pinned against a wall: a hard push
 *                    back-drives the servo and the nectar can go under. At a wall, switch to STOW or FLOOR -
 *                    in FILTER the roller hits the wall before the intake can reach a ball against it.
 *   FLOWER (+7.1 deg) at a flower: intake ON, drive in slowly until the roller touches the posts, wait, back
 *                    out ~60 mm and in again if a ball sits on the roller (the bigger sleeves make this rarer).
 *   FLOOR  (-10.3 deg) GARDEN / wall: drive in until the roller touches the wall, back out with the intake on.
 *
 * Blocker: STOWED while driving (INIT stows it). It must be DEPLOYED to shoot: holding FEED deploys it and the
 * windmill starts BLOCKER_SETTLE_S later; while FEED is held it can't be stowed. Press X to stow it again
 * before driving off (or leave it down if an opponent is pushing from behind).
 *
 * Power, INIT and the 18 in rule (R102 / R103 / G304):
 *   - Robot switched ON but no OpMode INIT yet = servos get NO signal = the Stinger is limp (same as power off).
 *   - Pressing INIT moves the Stinger straight to STOW at full speed: HANDS CLEAR of the roller and the stops.
 *   - The robot must be inside 18 in and motionless after INIT. At inspection: run INIT, then tell the
 *     inspector "the robot is live". Holding STOW for minutes is fine: 82 deg is 2 deg short of the 84 deg stop,
 *     so the servo holds the arm without pushing into anything (never set STOW to 84).
 *   - After AUTO the servos go limp until this OpMode's INIT: the arm may droop, that is fine (no 18 in rule
 *     during the match). INIT puts it back to STOW.
 *.
 *
 *
 *
 *
 * 0.87
 * 0.45
 *
 * Hardware configuration (Driver Hub > Configure Robot):
 *   Motors : left_front_drive, right_front_drive, left_back_drive, right_back_drive, intake, ShooterMotor
 *   Servos : stinger     -> "Servo" (NOT continuous)
 *            blocker -> "Servo" (NOT continuous)
 *            windmill    -> "Continuous Rotation Servo"
 *   Both torque servos must be in STANDARD (position) mode - check with the goBILDA servo programmer.
 *
 * FIRST TIME: follow the CALIBRATE steps below in this order: (1) STINGER_SETUP_MODE, STINGER_DIR and
 * STINGER_LEVEL_POS, (2) the Stinger poses, (3) BLOCKER_DEPLOY_POS / BLOCKER_STOW_POS, (4) windmill, (5) SHOOT_RPM (one speed).
 */

package org.firstinspires.ftc.teamcode.TeleOP;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "QK C: V5.1 (Stinger + Blocker)", group = "QK")
public class AI_Code extends OpMode {

    // ============================================================================ SETTINGS TO TUNE
    // Driving: full power, plus a SLOW mode for lining up (left bumper switches it on and off).
    static final double DRIVE_SPEED = 1.0;   // 100 % at full stick
    static final double SLOW_SPEED  = 0.35;  // slow mode: 35 %
    // 1 = straight line (stick halfway = half power, like the old code); 2 = gentler near the middle.
    static final double DRIVE_CURVE = 2.0;
    // CHECK: stick forward = all 4 wheels roll forward; stick right = robot strafes right. If one wheel turns
    // the wrong way, flip FORWARD/REVERSE for that motor in init().

    // ---- Launcher (same as TeleOp A) ----
    static final double TICKS_PER_REV = 28.0;   // 19.2:1 Yellow Jacket converted to 1:1 (6000 RPM motor)
    static final PIDFCoefficients LAUNCHER_PIDF = new PIDFCoefficients(40, 0, 0, 12.5);
    static final double READY_TOLERANCE = 0.03, SHOT_DIP = 0.06;
    // One long buzz on the OPERATOR's gamepad when the launcher first reaches its target speed (ready to shoot).
    static final int READY_RUMBLE_MS = 500;
    // The 75 degree tip is fitted on the hood (nothing to select in code). The tip tests showed it scores from
    // every spot at the same speed, so there is ONE launcher speed. The operator's D-pad can trim it in steps
    // of 25 if shots drift (e.g. a low battery); Y puts it back to SHOOT_RPM.
    static final int TIP_DEG = 75;                       // for telemetry only
    static final double SHOOT_RPM = 1372;                // from the team's tip tests (11/24)
    static final double MIN_RPM = 1100, MAX_RPM = 1700, RPM_STEP = 25;

    // ---- Windmill (feeder) ----
    // CALIBRATE (step 4): 1.0 = full speed. Start at 0.7: a slightly slower flap gives the flywheel more time
    // between balls and pushes each ball more gently into the lane. Run 20 shots:
    //   - feeds cleanly and shots are consistent -> keep it (try 0.6 too, pick the more consistent one).
    //   - hesitates / stalls on a ball -> go back up (0.8 - 1.0) and use FEED_GAP_S below for spacing instead.
    // Below about 0.4 a continuous servo has little push and may just hum - don't go that low.
    // CHECK: if the windmill turns the wrong way, change FORWARD to REVERSE for the windmill in init().
    static final double WINDMILL_FEED_POWER = 0.7;
    // Extra wait (seconds) after each detected shot before the windmill moves again ("pulse feed").
    // 0 = off: the windmill only waits for the flywheel to get back to speed (that already works).
    // If shots 2-4 of a burst go short/long, try 0.15 - 0.25.
    static final double FEED_GAP_S = 0.0;

    // ---- Stinger ----
    // The torque servo turns 300 degrees for positions 0.0 -> 1.0, so 1 degree = 1/300 of the range.
    static final double SERVO_DEG_PER_UNIT = 300.0;
    // CALIBRATE (step 1) - do this FIRST, before the arm can hit anything:
    //  a. STINGER_SETUP_MODE = true: INIT and START send the servo to LEVEL (position STINGER_LEVEL_POS = 0.50)
    //     instead of STOW, so a wrong STINGER_DIR can't slam the arm into a stop.
    //  b. With the servo powered at 0.50, bolt the right arm on LEVEL (build guide step 5).
    //  c. Press the DRIVER's D-pad UP once: the arm must go UP 1 degree. If it goes DOWN, change STINGER_DIR.
    //  d. Press D-pad up/down until the arm is exactly level: use the telemetry "roller bottom" value -
    //     at 0 deg a BIG (D26, middle) sleeve bottom is 17 mm above the floor, a small (D16, end) sleeve 22 mm.
    //     Measure with a ruler under a big middle sleeve.
    //  e. Copy the telemetry "LEVEL pos (arm level now)" into STINGER_LEVEL_POS.
    //  f. STINGER_SETUP_MODE = false, re-deploy, and check the poses (step 2 below).
    static final boolean STINGER_SETUP_MODE = false;
    static double STINGER_LEVEL_POS = 0.50;
    // +1 or -1: which way the servo turns (see step 1c).
    static final double STINGER_DIR = -1;
    // D26 SLEEVES (11/24): the middle 4 sleeves are D26 (radius 13); the outer 2 on each side stay D16 (radius 8)
    // so the intake-gear side keeps its stow clearance. All angles below are for the D26 sleeves.
    // Back to all-D16 sleeves? Use the old values: R 8.0, FILTER 45.4, FLOWER -1.4, FLOOR -15.0, MIN -15.0.
    // Arm geometry (from the CAD): pivot 30 mm above the floor, pivot -> roller centre 81.4 mm.
    // Roller centre height = 30 + 81.4 * sin(angle) mm above the tile.
    static final double STINGER_PIVOT_MM = 30.0, STINGER_ARM_MM = 81.4, STINGER_SLEEVE_R_MM = 13.0;
    // Arm angles in degrees from level (+ = up). The printed stops are at +84 and -14.5 deg.
    // CALIBRATE (step 2): check each pose against its target; fix the angle here if needed.
    //   STOW   82 deg : 2 deg short of the stow stop (it must NOT press on it - feel it: no hum). With the robot
    //                   against a wall, paper must slide between the big roller and the wall (the floor stops touch);
    //                   the small end sleeve about 12 mm from the intake's big gear, also with the intake lifted.
    //   FILTER 50.7 deg: big sleeve bottom 80 mm above the floor. Test: a pollen must roll under without
    //                   touching, a nectar must never get under. 1 deg here = about 1 mm of height.
    //   FLOWER +7.1 deg: roller centre 40 mm above the floor (big sleeve bottom 27 mm). Tune +/-2 deg at a real
    //                   flower: count the "pumps" needed per flower and keep the angle with the fewest.
    //   FLOOR -10.3 deg: big sleeve bottom 2.5 mm above the tile (a sheet of paper must slide under). The arm no
    //                   longer rests on the floor stop (-14.5): the servo holds it in the air.
    // 24 in: with the D26 sleeves the robot is 608.6 of 609.6 mm with the Stinger level AND the Blocker at its
    // furthest. Do not fit sleeves bigger than D26 (D28 = exactly 24 in, no margin).
    static final double STINGER_STOW_DEG = 82.0;    // D26: big roller ~4.7 mm behind the floor stops (wall at start); gear-side D16 sleeves ~10 mm from the intake gear; 2 deg short of the 84 stop
    static final double STINGER_FILTER_DEG = 50.7;  // D26 bottom 80 mm (centre 93): pollen (71) passes under, nectar doesn't
    static final double STINGER_FLOWER_DEG = 7.1;   // roller centre 40 mm above the tile (best for D26 at the flower)
    static final double STINGER_FLOOR_DEG = -10.3;  // D26 bottom 2.5 mm above the tile
    static final double STINGER_MIN_DEG = -11.5, STINGER_MAX_DEG = 85.0;   // -11.5: D26 bottom ~0.8 mm; lower presses into the tile
    static final double STINGER_NUDGE_DEG = 1.0;    // one D-pad press
    // true = the Stinger goes to FILTER as soon as START is pressed (match default in the open field).
    // Leave false while testing; switch on once the drivers are used to it.
    static final boolean FILTER_AT_START = false;

    // ---- Blocker ----
    // CALIBRATE (step 3) the two ends so the arms JUST TOUCH the printed stops (never press into them - the
    // servo would push all the time and get hot; if you hear the servo hum at an end, it is pressing):
    //  1. Set BLOCKER_CALIBRATION_MODE = true and run. Press X to go to DEPLOY.
    //  2. Move with the OPERATOR's left stick until both arms just touch the bottom stops (bar centre
    //     65 mm above the floor). Copy "Blocker servo pos" into BLOCKER_DEPLOY_POS.
    //  3. Press X (STOW) and move until the bar just rests on both towers. Copy it into BLOCKER_STOW_POS.
    //  4. Set BLOCKER_CALIBRATION_MODE = false again. The servo turns about 0.38 of its range between the two.
    // Until this is done the starting guesses may be off: on the first INIT watch the Blocker and press
    // STOP if it drives hard into a stop.
    static double BLOCKER_DEPLOY_POS = 0.31;   // starting guesses (from the CAD); calibrate!
    static double BLOCKER_STOW_POS   = 0.69;
    static final boolean BLOCKER_CALIBRATION_MODE = false;  // true: lets the stick go 15 % past both ends
    static final double BLOCKER_DEPLOY_DEG = -23.5, BLOCKER_STOW_DEG = 91.0;   // arm angles at the stops (for display)
    static final double BLOCKER_MANUAL_RATE = 0.6;   // full stick = 60 % of the deploy->stow travel per second
    // The Blocker must be DEPLOYED to shoot. Holding FEED deploys it; the windmill starts this long after the
    // Blocker was last moved (the servo has no sensor, so we wait for it to get there). CALIBRATE: watch a deploy
    // from STOW - if the bar is still moving when the first ball goes, add 0.1 s.
    static final double BLOCKER_SETTLE_S = 0.6;

    // ============================================================================ HARDWARE
    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive, intake;
    private DcMotorEx launcher;
    private CRServo windmill;
    private Servo stinger;                 // a normal (position) servo: setPosition(0.0 .. 1.0)
    private Servo blocker;

    // ============================================================================ STATE
    private boolean slowMode = false;     // toggled with the driver's left bumper
    private boolean launcherOn = false;
    private double targetRpm = SHOOT_RPM;
    private int shots = 0;
    private boolean shotArmed = false;
    private boolean readyAnnounced = false;  // true once we have buzzed for this target speed
    private double announcedRpm = 0;         // the target speed we buzzed for
    private double feedPausedUntil = 0;      // pulse feed: the windmill waits until this time (seconds)
    private double stingerDeg = STINGER_STOW_DEG;  // the angle we are commanding right now
    private String stingerPose = "STOW";
    // Blocker position as a fraction of the way from DEPLOY (0.0) to STOW (1.0).
    // Working in this fraction means the code is right whichever way the servo turns.
    private double blockerFrac = 1.0;
    private double blockerMovedAt = 0;     // when the Blocker was last commanded to move (seconds)
    private double lastTime = 0;           // for the manual stick rate (seconds)

    // ============================================================================ INIT
    @Override
    public void init() {
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake          = hardwareMap.get(DcMotor.class, "intake");
        launcher        = hardwareMap.get(DcMotorEx.class, "ShooterMotor");
        windmill        = hardwareMap.get(CRServo.class, "windmill");
        stinger        = hardwareMap.get(Servo.class, "Stinger");
        blocker      = hardwareMap.get(Servo.class, "Blocker");

        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive, intake})
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // same line for each motor in the list

        launcher.setDirection(DcMotor.Direction.FORWARD);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, LAUNCHER_PIDF);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        windmill.setDirection(DcMotorSimple.Direction.FORWARD);
        windmill.setPower(0);

        // The Stinger goes to STOW as soon as INIT is pressed and holds there, so the robot is inside
        // the 18 in box at the start (R103.B allows servos to hold the starting position after INIT).
        // HANDS CLEAR: it moves at full speed from wherever it drooped to.
        // In setup mode it goes to LEVEL instead (safe whichever way STINGER_DIR is set).
        if (STINGER_SETUP_MODE) setStinger(0.0, "SETUP: LEVEL");
        else setStinger(STINGER_STOW_DEG, "STOW");
        // The Blocker also starts STOWED (bar resting on the towers - gravity keeps it there).
        setBlocker(1.0);
        telemetry.addData("Status", STINGER_SETUP_MODE ? "SETUP MODE - Stinger at LEVEL - press START"
                : "Initialized - Stinger and Blocker stowed - press START");
    }

    @Override
    public void start() {
        lastTime = getRuntime();   // start the clock for the manual Blocker stick
        if (FILTER_AT_START && !STINGER_SETUP_MODE) setStinger(STINGER_FILTER_DEG, "FILTER");
    }

    // ============================================================================ LOOP
    @Override
    public void loop() {
        // ---------------- DRIVER (gamepad 1) ----------------
        // Slow mode: ONE press of the left bumper switches it on, the next press switches it off
        // (no need to hold it while driving). The gamepad buzzes once for SLOW and twice for FULL speed
        // (if it can rumble), and PS4/PS5-style gamepads glow orange in slow mode and blue at full speed.
        if (gamepad1.leftBumperWasPressed()) {
            slowMode = !slowMode;
            gamepad1.rumbleBlips(slowMode ? 1 : 2);
            if (slowMode) gamepad1.setLedColor(1.0, 0.4, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
            else          gamepad1.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
        }
        double speed = slowMode ? SLOW_SPEED : DRIVE_SPEED;
        // Pushing a stick forward gives a NEGATIVE number, so we flip it with "-".
        // curve() makes small stick movements extra gentle; a full push is still full speed.
        mecanumDrive(curve(-gamepad1.left_stick_y) * speed, curve(gamepad1.left_stick_x) * speed,
                curve(gamepad1.right_stick_x) * speed);
        intake.setPower(gamepad1.right_trigger - gamepad1.left_trigger);

        // Stinger: one button per exact pose; the D-pad moves it 1 degree at a time from wherever it is.
        // In setup mode only the D-pad works (the poses would be wrong until STINGER_DIR is checked).
        if (!STINGER_SETUP_MODE) {
            if (gamepad1.yWasPressed()) setStinger(STINGER_STOW_DEG, "STOW");
            if (gamepad1.xWasPressed()) setStinger(STINGER_FILTER_DEG, "FILTER");
            if (gamepad1.bWasPressed()) setStinger(STINGER_FLOWER_DEG, "FLOWER");
            if (gamepad1.aWasPressed()) setStinger(STINGER_FLOOR_DEG, "FLOOR");
        }
        if (gamepad1.dpadUpWasPressed())   setStinger(stingerDeg + STINGER_NUDGE_DEG, "manual");
        if (gamepad1.dpadDownWasPressed()) setStinger(stingerDeg - STINGER_NUDGE_DEG, "manual");

        // ---------------- OPERATOR (gamepad 2) ----------------
        if (gamepad2.dpadUpWasPressed())    targetRpm = Range.clip(targetRpm + RPM_STEP, MIN_RPM, MAX_RPM);
        if (gamepad2.dpadDownWasPressed())  targetRpm = Range.clip(targetRpm - RPM_STEP, MIN_RPM, MAX_RPM);
        if (gamepad2.yWasPressed())         targetRpm = SHOOT_RPM;
        if (gamepad2.backWasPressed())      shots = 0;
        if (gamepad2.aWasPressed())         launcherOn = !launcherOn;

        // Blocker: X jumps to the other end; the left stick moves it smoothly (up = toward STOW).
        // While FEED is held the Blocker is forced DOWN (we only shoot with it deployed).
        double now = getRuntime(), dt = now - lastTime;  // seconds since the last loop
        lastTime = now;
        boolean feedHeld = gamepad2.right_bumper;
        boolean xPressed = gamepad2.xWasPressed();       // read every loop, so a press during FEED is dropped
        if (feedHeld) {
            if (blockerFrac > 0.0) setBlocker(0.0);      // deploy it (the settle timer starts now)
        } else {
            if (xPressed) setBlocker(blockerFrac > 0.5 ? 0.0 : 1.0);
            double stick = -gamepad2.left_stick_y;       // push up = positive
            if (Math.abs(stick) > 0.15) setBlocker(blockerFrac + stick * BLOCKER_MANUAL_RATE * dt);   // 0.15 = dead zone
        }

        // Feeding: the feed button AND the Blocker fully deployed (and given time to get there).
        boolean blockerReady = blockerFrac <= 0.0 && now - blockerMovedAt >= BLOCKER_SETTLE_S;
        runLauncher(feedHeld && blockerReady);

        // ---------------- TELEMETRY ----------------
        telemetry.addData("Drive", slowMode ? "SLOW (left bumper = full speed)" : "FULL speed");
        telemetry.addData("Stinger", "%s  %.1f deg  (servo pos %.3f)", stingerPose, stingerDeg, stinger.getPosition());
        telemetry.addData("Stinger roller bottom (calc)", "%.0f mm above floor (centre %.0f mm)",
                rollerCentreMm(stingerDeg) - STINGER_SLEEVE_R_MM, rollerCentreMm(stingerDeg));
        if (STINGER_SETUP_MODE || stingerPose.equals("manual"))
            telemetry.addData("Stinger LEVEL pos (arm level now)", "%.3f   (if at FLOWER now: %.3f)",
                    stinger.getPosition(), stinger.getPosition() - STINGER_DIR * STINGER_FLOWER_DEG / SERVO_DEG_PER_UNIT);
        telemetry.addData("Blocker", "%s  about %.0f deg  (Blocker servo pos %.3f)",
                blockerFrac <= 0.0 ? "DEPLOYED" : blockerFrac >= 1.0 ? "STOWED" : "between", blockerAngle(), blocker.getPosition());
        if (feedHeld && !blockerReady) telemetry.addData("FEED", "waiting - Blocker deploying");
        telemetry.addData("Tip", "%d deg (fixed)   shoot RPM %.0f%s", TIP_DEG, SHOOT_RPM,
                targetRpm != SHOOT_RPM ? String.format("  (trimmed to %.0f - Y resets)", targetRpm) : "");
        telemetry.addData("Launcher", launcherOn ? "ON" : "off");
        telemetry.addData("RPM target / actual", "%.0f / %.0f", targetRpm, currentRpm());
        telemetry.addData("Ready to feed", isReady() ? "YES" : "no (waiting for speed)");
        telemetry.addData("Windmill", "feed power %.2f, gap after each shot %.2f s", WINDMILL_FEED_POWER, FEED_GAP_S);
        telemetry.addData("Shots counted", shots);
    }

    @Override
    public void stop() {
        launcher.setPower(0);
        windmill.setPower(0);
    }

    // ============================================================================ HELPERS
    /** Command the Stinger to an angle (degrees from level, + = up), never past the printed stops. */
    void setStinger(double deg, String poseName) {
        stingerDeg = Range.clip(deg, STINGER_MIN_DEG, STINGER_MAX_DEG);
        stingerPose = poseName;
        double pos = STINGER_LEVEL_POS + STINGER_DIR * stingerDeg / SERVO_DEG_PER_UNIT;
        stinger.setPosition(Range.clip(pos, 0.0, 1.0));
    }

    /** Roller centre height above the floor (mm) at an arm angle - for telemetry, to check with a ruler. */
    double rollerCentreMm(double deg) { return STINGER_PIVOT_MM + STINGER_ARM_MM * Math.sin(Math.toRadians(deg)); }

    /** Move the Blocker to a fraction of the way from DEPLOY (0) to STOW (1), never past the stops
     *  (in calibration mode it may go 15 % further, to find where the stops really are). */
    void setBlocker(double frac) {
        double lo = BLOCKER_CALIBRATION_MODE ? -0.15 : 0.0, hi = BLOCKER_CALIBRATION_MODE ? 1.15 : 1.0;
        double newFrac = Range.clip(frac, lo, hi);
        if (newFrac != blockerFrac) blockerMovedAt = getRuntime();   // restart the settle timer
        blockerFrac = newFrac;
        blocker.setPosition(Range.clip(BLOCKER_DEPLOY_POS + blockerFrac * (BLOCKER_STOW_POS - BLOCKER_DEPLOY_POS), 0.0, 1.0));
    }

    /** Approximate arm angle (degrees from level, + = up) for telemetry and the feed interlock. */
    double blockerAngle() { return BLOCKER_DEPLOY_DEG + blockerFrac * (BLOCKER_STOW_DEG - BLOCKER_DEPLOY_DEG); }

    /** Stick curve: keeps the sign, raises the size to the power DRIVE_CURVE.
     *  With 2: a half push gives 25 % power (fine control), a full push still gives 100 %. */
    double curve(double v) { return Math.copySign(Math.pow(Math.abs(v), DRIVE_CURVE), v); }

    void mecanumDrive(double forward, double strafe, double rotate) {
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);
        leftFrontDrive.setPower((forward + strafe + rotate) / denominator);
        rightFrontDrive.setPower((forward - strafe - rotate) / denominator);
        leftBackDrive.setPower((forward - strafe + rotate) / denominator);
        rightBackDrive.setPower((forward + strafe - rotate) / denominator);
    }

    double rpmToTicks(double rpm) { return rpm * TICKS_PER_REV / 60.0; }
    double currentRpm() { return launcher.getVelocity() * 60.0 / TICKS_PER_REV; }
    boolean isReady() { return launcherOn && currentRpm() >= targetRpm * (1.0 - READY_TOLERANCE); }

    /** Hold the launcher speed; run the windmill only while the wheel is at speed (pause to recover),
     *  and (pulse feed) not until FEED_GAP_S has passed since the last shot. */
    void runLauncher(boolean feedHeld) {
        if (launcherOn) launcher.setVelocity(rpmToTicks(targetRpm));
        else launcher.setPower(0);
        boolean ready = isReady();

        // "Ready" buzz: ONE long buzz the first time the wheel reaches its target speed. It does not buzz
        // again after every shot (the wheel dips and recovers while feeding) or if the speed wobbles
        // around the limit - only after the launcher is switched off and on, or the target RPM changes.
        // (Short blips on the driver's gamepad mean slow mode; this long buzz means "ready to shoot".)
        if (!launcherOn || targetRpm != announcedRpm) readyAnnounced = false;
        if (ready && !readyAnnounced) {
            gamepad2.rumble(READY_RUMBLE_MS);
            readyAnnounced = true;
            announcedRpm = targetRpm;
        }

        boolean gapOver = getRuntime() >= feedPausedUntil;
        windmill.setPower(feedHeld && ready && gapOver ? WINDMILL_FEED_POWER : 0);
        if (ready) shotArmed = true;
        if (shotArmed && feedHeld && currentRpm() < targetRpm * (1.0 - SHOT_DIP)) {
            shots++;
            shotArmed = false;
            feedPausedUntil = getRuntime() + FEED_GAP_S;   // 0 = no extra wait
        }
    }
}
