package org.firstinspires.ftc.teamcode.competition;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.RobotHardware;

import java.util.List;

@Autonomous(
        name = "BioBuzzAutoShootHiveAndPark",
        group = "Competition"
)

public class BioBuzzAutoShootHiveAndPark extends LinearOpMode {

    // ==========================================
    // HARDWARE
    // ==========================================

    private RobotHardware robotHardware;
    private Limelight3A limelight;

    private final ElapsedTime timer = new ElapsedTime();

    // ==========================================
    // ALLIANCE
    // ==========================================

    private enum Alliance {
        RED,
        BLUE
    }

    private Alliance alliance = Alliance.RED;

    // ==========================================
    // LIMELIGHT SETTINGS
    // ==========================================

    // Change this to the actual AprilTag pipeline index
    // configured in your Limelight.
    private static final int APRILTAG_PIPELINE = 0;

    private static final double ALIGN_TOLERANCE = 1.0;

    private static final double ALIGN_TIMEOUT = 3.0;

    private static final double ALIGN_GAIN = 0.020;

    private static final double MAX_ALIGN_POWER = 0.25;

    // ==========================================
    // INDIVIDUAL APRILTAG OFFSETS
    // ==========================================

    // These are initial values, NOT measured calibration.
    // Positive values represent desired TX in degrees.

    private double getTagOffset(int id) {

        switch (id) {

            case 30: return 0.0;
            case 31: return 0.0;
            case 32: return 0.0;
            case 33: return 0.0;

            case 42: return 0.0;
            case 43: return 0.0;
            case 44: return 0.0;
            case 45: return 0.0;

            default: return 0.0;
        }
    }

    // ==========================================
    // LAUNCHER SETTINGS
    // ==========================================

    private static final double LAUNCHER_VELOCITY = 1250;

    private static final double LAUNCHER_TOLERANCE = 50;

    private static final double LAUNCHER_TIMEOUT = 4.0;

    // ==========================================
    // SHOOTING SETTINGS
    // ==========================================

    private static final int POLLEN_COUNT = 4;

    private static final double FEED_POWER = 0.50;

    private static final double WINDMILL_POWER = 1.0;

    private static final long FEED_TIME_MS = 450;

    private static final long RECOVERY_TIME_MS = 350;

    // ==========================================
    // FIELD MOVEMENT SETTINGS
    // ==========================================

    // Starting values only.
    // Calibrate on the actual FTC field.

    private static final double APPROACH_POWER = 0.30;

    private static final double APPROACH_TIME = 1.50;

    private static final double PARK_STRAFE_POWER = 0.30;

    private static final double PARK_STRAFE_TIME = 1.40;

    private static final double PARK_FORWARD_POWER = 0.30;

    private static final double PARK_FORWARD_TIME = 1.80;

    // ==========================================
    // INITIALIZATION
    // ==========================================

    @Override
    public void runOpMode() throws InterruptedException {

        robotHardware = new RobotHardware(hardwareMap);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        robotHardware.launcherTargetVelocity =
                robotHardware.DEFAULT_LAUNCHER_VELOCITY;

        stopEverything();

        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        telemetry.addLine("BioBuzz Autonomous Ready");

        telemetry.addData("Limelight", "Initialized");

        telemetry.addData(
                "Pipeline",
                APRILTAG_PIPELINE
        );

        telemetry.addLine("X = RED");
        telemetry.addLine("B = BLUE");

        telemetry.update();

        boolean previousX = false;
        boolean previousB = false;

        // ======================================
        // ALLIANCE SELECTION DURING INIT
        // ======================================

        while (!isStarted() && !isStopRequested()) {

            if (gamepad1.x && !previousX) {
                alliance = Alliance.RED;
            }

            if (gamepad1.b && !previousB) {
                alliance = Alliance.BLUE;
            }

            previousX = gamepad1.x;
            previousB = gamepad1.b;

            telemetry.addData(
                    "Selected Alliance",
                    alliance
            );

            telemetry.addData(
                    "Red Tags",
                    "30, 31, 32, 33"
            );

            telemetry.addData(
                    "Blue Tags",
                    "42, 43, 44, 45"
            );

            telemetry.addLine("Press PLAY to begin");

            telemetry.update();

            idle();
        }

        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        waitForStart();

        if (!opModeIsActive()) {
            limelight.stop();
            return;
        }

        try {

            // ==================================
            // STEP 1: APPROACH HIVE
            // ==================================

            telemetry.addLine("STEP 1: Approaching Hive");
            telemetry.update();

            driveForTime(
                    APPROACH_POWER,
                    0,
                    0,
                    APPROACH_TIME
            );

            if (!opModeIsActive()) return;

            // ==================================
            // STEP 2: LIMELIGHT ALIGNMENT
            // ==================================

            telemetry.addLine("STEP 2: Aligning with Hive");
            telemetry.update();

            boolean aligned = alignToHive();

            if (!opModeIsActive()) return;

            // ==================================
            // STEP 3: SHOOT FOUR POLLENS
            // ==================================

            if (aligned) {

                telemetry.addLine("STEP 3: Spinning up launcher");
                telemetry.update();

                boolean launcherReady = waitForLauncher();

                if (!opModeIsActive()) return;

                if (launcherReady) {

                    telemetry.addLine("Shooting 4 pollens");
                    telemetry.update();

                    shootFourPollens();

                } else {

                    telemetry.addLine(
                            "Launcher timeout - shooting aborted"
                    );

                    telemetry.update();
                }

            } else {

                telemetry.addLine(
                        "Hive alignment failed - shooting aborted"
                );

                telemetry.update();
            }

            if (!opModeIsActive()) return;

            // ==================================
            // STEP 4: STOP SHOOTING MECHANISMS
            // ==================================

            stopShootingMechanisms();

            // ==================================
            // STEP 5: PARK AT LOADING ZONE
            // ==================================

            telemetry.addLine("STEP 5: Parking at Loading Zone");
            telemetry.addData("Alliance", alliance);
            telemetry.update();

            // The robot faces its Hive.
            // Robot-relative LEFT points toward the
            // appropriate outside field boundary:
            // Red = field left, Blue = field right.

            driveForTime(
                    0,
                    -PARK_STRAFE_POWER,
                    0,
                    PARK_STRAFE_TIME
            );

            if (!opModeIsActive()) return;

            // Continue forward toward the Loading Zone.

            driveForTime(
                    PARK_FORWARD_POWER,
                    0,
                    0,
                    PARK_FORWARD_TIME
            );

            // ==================================
            // STEP 6: AUTONOMOUS COMPLETE
            // ==================================

            stopEverything();

            telemetry.addLine("AUTONOMOUS COMPLETE");

            telemetry.addData(
                    "Alliance",
                    alliance
            );

            telemetry.addData(
                    "Destination",
                    alliance == Alliance.RED
                            ? "Red Loading Zone"
                            : "Blue Loading Zone"
            );

            telemetry.update();

            sleep(500);

        } finally {

            stopEverything();
            limelight.stop();
        }
    }

    // ==========================================
    // LIMELIGHT APRILTAG ALIGNMENT
    // ==========================================

    private boolean alignToHive()
            throws InterruptedException {

        timer.reset();

        while (opModeIsActive() &&
                timer.seconds() < ALIGN_TIMEOUT) {

            LLResult result = limelight.getLatestResult();

            if (result == null || !result.isValid()) {

                robotHardware.mecanumDrive(0, 0, 0);

                telemetry.addData(
                        "Limelight",
                        "Waiting for valid result"
                );

                telemetry.update();

                idle();
                continue;
            }

            List<LLResultTypes.FiducialResult> tags =
                    result.getFiducialResults();

            if (tags == null || tags.isEmpty()) {

                robotHardware.mecanumDrive(0, 0, 0);

                telemetry.addData(
                        "AprilTags",
                        "No tags detected"
                );

                telemetry.update();

                idle();
                continue;
            }

            LLResultTypes.FiducialResult bestTag = null;

            double smallestError = Double.MAX_VALUE;

            // Select the closest-to-center tag belonging
            // to the selected alliance.

            for (LLResultTypes.FiducialResult tag : tags) {

                int id = tag.getFiducialId();

                boolean correctAlliance;

                if (alliance == Alliance.RED) {

                    correctAlliance =
                            id >= 30 && id <= 33;

                } else {

                    correctAlliance =
                            id >= 42 && id <= 45;
                }

                if (!correctAlliance) {
                    continue;
                }

                double error =
                        tag.getTargetXDegrees()
                                - getTagOffset(id);

                if (Math.abs(error) < smallestError) {

                    smallestError = Math.abs(error);

                    bestTag = tag;
                }
            }

            if (bestTag == null) {

                robotHardware.mecanumDrive(0, 0, 0);

                telemetry.addData(
                        "Alignment",
                        "No alliance-specific tag"
                );

                telemetry.update();

                idle();
                continue;
            }

            int selectedTagID =
                    bestTag.getFiducialId();

            double tx =
                    bestTag.getTargetXDegrees();

            double targetOffset =
                    getTagOffset(selectedTagID);

            double error = tx - targetOffset;

            telemetry.addData(
                    "Alliance",
                    alliance
            );

            telemetry.addData(
                    "Selected Tag",
                    selectedTagID
            );

            telemetry.addData(
                    "TX",
                    "%.2f degrees",
                    tx
            );

            telemetry.addData(
                    "Tag Offset",
                    "%.2f degrees",
                    targetOffset
            );

            telemetry.addData(
                    "Alignment Error",
                    "%.2f degrees",
                    error
            );

            if (Math.abs(error) <= ALIGN_TOLERANCE) {

                robotHardware.mecanumDrive(0, 0, 0);

                telemetry.addData(
                        "Alignment",
                        "COMPLETE"
                );

                telemetry.update();

                return true;
            }

            // Positive TX commands robot-relative right strafe.
            // Verify the direction during a low-power test.

            double strafePower = clip(
                    error * ALIGN_GAIN,
                    -MAX_ALIGN_POWER,
                    MAX_ALIGN_POWER
            );

            robotHardware.mecanumDrive(
                    0,
                    strafePower,
                    0
            );

            telemetry.addData(
                    "Strafe Correction",
                    "%.3f",
                    strafePower
            );

            telemetry.update();

            idle();
        }

        robotHardware.mecanumDrive(0, 0, 0);

        return false;
    }

    // ==========================================
    // LAUNCHER SPIN-UP
    // ==========================================

    private boolean waitForLauncher()
            throws InterruptedException {

        timer.reset();

        robotHardware.launcher.setVelocity(
                LAUNCHER_VELOCITY
        );

        while (opModeIsActive() &&
                timer.seconds() < LAUNCHER_TIMEOUT) {

            double velocity =
                    robotHardware.launcher.getVelocity();

            telemetry.addData(
                    "Launcher Speed",
                    "%.1f",
                    velocity
            );

            telemetry.addData(
                    "Target Speed",
                    "%.1f",
                    LAUNCHER_VELOCITY
            );

            telemetry.update();

            if (velocity >=
                    LAUNCHER_VELOCITY - LAUNCHER_TOLERANCE) {

                return true;
            }

            idle();
        }

        return false;
    }

    // ==========================================
    // SHOOT FOUR POLLENS
    // ==========================================

    private void shootFourPollens()
            throws InterruptedException {

        for (int i = 1; i <= POLLEN_COUNT; i++) {

            if (!opModeIsActive()) {
                break;
            }

            telemetry.addData(
                    "Pollen",
                    "%d / %d",
                    i,
                    POLLEN_COUNT
            );

            telemetry.update();

            // Feed one pollen.

            robotHardware.intake.setPower(FEED_POWER);

            robotHardware.leftIntakeServo.setPower(
                    FEED_POWER
            );

            robotHardware.rightIntakeServo.setPower(
                    FEED_POWER
            );

            robotHardware.windmillServo.setPower(
                    WINDMILL_POWER
            );

            sleep(FEED_TIME_MS);

            stopFeedMechanisms();

            if (!opModeIsActive()) {
                break;
            }

            // Allow launcher to recover.

            sleep(RECOVERY_TIME_MS);
        }

        stopFeedMechanisms();
    }

    // ==========================================
    // DRIVE FOR TIME
    // ==========================================

    private void driveForTime(
            double forward,
            double strafe,
            double rotate,
            double seconds)
            throws InterruptedException {

        timer.reset();

        while (opModeIsActive() &&
                timer.seconds() < seconds) {

            robotHardware.mecanumDrive(
                    forward,
                    strafe,
                    rotate
            );

            telemetry.addData(
                    "Drive Time",
                    "%.2f / %.2f",
                    timer.seconds(),
                    seconds
            );

            telemetry.update();

            idle();
        }

        robotHardware.mecanumDrive(0, 0, 0);
    }

    // ==========================================
    // FEEDER SHUTDOWN
    // ==========================================

    private void stopFeedMechanisms() {

        robotHardware.intake.setPower(0);

        robotHardware.leftIntakeServo.setPower(0);

        robotHardware.rightIntakeServo.setPower(0);

        robotHardware.windmillServo.setPower(0);
    }

    // ==========================================
    // SHOOTING SHUTDOWN
    // ==========================================

    private void stopShootingMechanisms() {

        stopFeedMechanisms();

        robotHardware.launcher.setVelocity(0);
    }

    // ==========================================
    // COMPLETE ROBOT SHUTDOWN
    // ==========================================

    private void stopEverything() {

        if (robotHardware == null) {
            return;
        }

        robotHardware.mecanumDrive(0, 0, 0);

        stopShootingMechanisms();
    }

    // ==========================================
    // POWER LIMIT
    // ==========================================

    private double clip(
            double value,
            double minimum,
            double maximum) {

        return Math.max(
                minimum,
                Math.min(maximum, value)
        );
    }
}
