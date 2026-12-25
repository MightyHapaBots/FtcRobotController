package org.firstinspires.ftc.teamcode.competition;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import org.firstinspires.ftc.teamcode.util.RobotHardware;

import java.util.List;

@TeleOp(name = "BioBuzzTeleOpLimelight", group = "Competition")

public class BioBuzzTeleOp extends OpMode {

    // ==========================================
    // ROBOT HARDWARE
    // ==========================================

    private RobotHardware robotHardware;
    private Limelight3A limelight;

    // ==========================================
    // ALLIANCE SELECTION
    // ==========================================

    private enum Alliance {
        RED,
        BLUE
    }

    private Alliance selectedAlliance = Alliance.RED;

    // BioBuzz scoring-cell AprilTag IDs
    private static final int RED_TAG_FIRST = 30;
    private static final int RED_TAG_LAST = 37;

    private static final int BLUE_TAG_FIRST = 38;
    private static final int BLUE_TAG_LAST = 45;

    // ==========================================
    // LIMELIGHT CONFIGURATION
    // ==========================================

    // Set this to the actual AprilTag pipeline index
    // configured in your Limelight.
    private static final int APRILTAG_PIPELINE = 0;

    // ==========================================
    // AUTOMATIC ALIGNMENT SETTINGS
    // ==========================================

    private static final double TX_TOLERANCE = 1.5;

    private static final double TURN_KP = 0.015;

    private static final double DRIVE_KP = 0.025;

    private static final double MAX_TURN = 0.25;

    private static final double MAX_FORWARD = 0.20;

    private static final double MAX_TX_FOR_APPROACH = 8.0;

    private static final double DRIVE_DEADBAND = 0.15;

    // Change to +1.0 if testing proves that
    // the initial rotation direction is reversed.
    private static final double TURN_SIGN = -1.0;

    // ==========================================
    // VISION DATA
    // ==========================================

    private boolean targetVisible = false;

    private int detectedTagID = -1;

    private double rawTX = 0.0;

    private double correctedTX = 0.0;

    private double targetZInches = Double.NaN;

    private double targetArea = 0.0;

    private boolean correctPipeline = false;

    // ==========================================
    // AUTOMATIC MODE
    // ==========================================

    private boolean autoHiveEnabled = false;

    private boolean previousAutoButton = false;

    private boolean previousRedButton = false;

    private boolean previousBlueButton = false;

    // ==========================================
    // TAG CALIBRATION
    // ==========================================

    private static class TagCalibration {

        final double txCorrectionDegrees;

        final double stopTagZInches;

        TagCalibration(
                double txCorrectionDegrees,
                double stopTagZInches) {

            this.txCorrectionDegrees = txCorrectionDegrees;

            this.stopTagZInches = stopTagZInches;
        }
    }

    private TagCalibration getTagCalibration(int id) {

        switch (id) {

            // RED SCORING CELL

            case 30:
                return new TagCalibration(0.0, Double.NaN);

            case 31:
                return new TagCalibration(0.0, Double.NaN);

            case 32:
                return new TagCalibration(0.0, Double.NaN);

            case 33:
                return new TagCalibration(0.0, Double.NaN);


            // BLUE SCORING CELL

            case 42:
                return new TagCalibration(0.0, Double.NaN);

            case 43:
                return new TagCalibration(0.0, Double.NaN);

            case 44:
                return new TagCalibration(0.0, Double.NaN);

            case 45:
                return new TagCalibration(0.0, Double.NaN);

            default:
                return new TagCalibration(0.0, Double.NaN);
        }
    }

    // ==========================================
    // INITIALIZATION
    // ==========================================

    @Override
    public void init() {

        robotHardware = new RobotHardware(hardwareMap);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        telemetry.setMsTransmissionInterval(11);

        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        limelight.start();

        telemetry.addData("Status", "Initialized");

        telemetry.addData(
                "Limelight",
                "Starting"
        );

        telemetry.addData(
                "AprilTag Pipeline",
                APRILTAG_PIPELINE
        );

        telemetry.update();
    }

    // ==========================================
    // INITIALIZATION LOOP
    // ==========================================

    @Override
    public void init_loop() {

        updateAllianceSelection();

        LLStatus status = limelight.getStatus();

        telemetry.addData(
                "Status",
                "READY"
        );

        telemetry.addData(
                "Alliance",
                selectedAlliance
        );

        telemetry.addData(
                "Alliance Selection",
                "Gamepad 2 X = RED | B = BLUE"
        );

        if (status != null) {

            telemetry.addData(
                    "Pipeline",
                    status.getPipelineIndex()
            );

            telemetry.addData(
                    "Limelight FPS",
                    "%.1f",
                    status.getFps()
            );
        }

        telemetry.update();
    }

    // ==========================================
    // ALLIANCE SELECTION
    // ==========================================

    private void updateAllianceSelection() {

        if (gamepad1.x && !previousRedButton) {

            selectedAlliance = Alliance.RED;
        }

        if (gamepad1.b && !previousBlueButton) {

            selectedAlliance = Alliance.BLUE;
        }

        previousRedButton = gamepad1.x;

        previousBlueButton = gamepad1.b;
    }

    private boolean isScoringTag(int id) {

        if (selectedAlliance == Alliance.RED) {

            return id >= RED_TAG_FIRST &&
                   id <= RED_TAG_LAST;
        }

        return id >= BLUE_TAG_FIRST &&
               id <= BLUE_TAG_LAST;
    }

    // ==========================================
    // START
    // ==========================================

    @Override
    public void start() {

        robotHardware.launcherTargetVelocity =
                robotHardware.DEFAULT_LAUNCHER_VELOCITY;

        autoHiveEnabled = false;

        previousAutoButton = gamepad1.a;
    }

    // ==========================================
    // LIMELIGHT VISION PROCESSING
    // ==========================================

    private void updateLimelight() {

        targetVisible = false;

        detectedTagID = -1;

        targetZInches = Double.NaN;

        targetArea = 0.0;

        rawTX = 0.0;

        correctedTX = 0.0;

        LLStatus status = limelight.getStatus();

        correctPipeline =
                status != null &&
                status.getPipelineIndex() == APRILTAG_PIPELINE;

        if (!correctPipeline) {
            return;
        }

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        if (tags == null || tags.isEmpty()) {
            return;
        }

        LLResultTypes.FiducialResult bestTag = null;

        // Find the largest visible tag from
        // the selected alliance's scoring cell.

        for (LLResultTypes.FiducialResult tag : tags) {

            if (!isScoringTag(tag.getFiducialId())) {
                continue;
            }

            if (bestTag == null ||
                    tag.getTargetArea() > bestTag.getTargetArea()) {

                bestTag = tag;
            }
        }

        if (bestTag == null) {
            return;
        }

        detectedTagID = bestTag.getFiducialId();

        rawTX = bestTag.getTargetXDegrees();

        targetArea = bestTag.getTargetArea();

        TagCalibration calibration =
                getTagCalibration(detectedTagID);

        correctedTX =
                rawTX + calibration.txCorrectionDegrees;

        // Camera-space pose is reported in meters.
        Pose3D targetPose =
                bestTag.getTargetPoseCameraSpace();

        if (targetPose != null) {

            double cameraZ =
                    targetPose.getPosition().z;

            if (cameraZ > 0) {

                targetZInches =
                        cameraZ * 39.3701;
            }
        }

        targetVisible = true;
    }

    // ==========================================
    // AUTOMATIC MODE TOGGLE
    // ==========================================

    private void updateAutoToggle() {

        if (gamepad1.a && !previousAutoButton) {

            autoHiveEnabled = !autoHiveEnabled;
        }

        previousAutoButton = gamepad1.a;
    }

    // ==========================================
    // MATH HELPER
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

    // ==========================================
    // AUTOMATIC HIVE ALIGNMENT
    // ==========================================

    private double calculateAlignmentTurn() {

        if (!targetVisible) {
            return 0.0;
        }

        if (Math.abs(correctedTX) <= TX_TOLERANCE) {
            return 0.0;
        }

        double turn =
                TURN_SIGN * correctedTX * TURN_KP;

        return clip(
                turn,
                -MAX_TURN,
                MAX_TURN
        );
    }

    // ==========================================
    // AUTOMATIC HIVE APPROACH
    // ==========================================

    private void updateAutomaticHiveApproach() {

        if (!targetVisible) {

            // Stop all automatic movement
            // if the target disappears.

            robotHardware.mecanumDrive(0, 0, 0);

            telemetry.addData(
                    "Auto Hive",
                    "TARGET LOST - STOPPED"
            );

            return;
        }

        double turn = calculateAlignmentTurn();

        double forward = 0.0;

        TagCalibration calibration =
                getTagCalibration(detectedTagID);

        boolean distanceCalibrated =
                !Double.isNaN(calibration.stopTagZInches) &&
                calibration.stopTagZInches > 0;

        // Only approach when the tag is reasonably centered.

        if (Math.abs(correctedTX) <= MAX_TX_FOR_APPROACH &&
                distanceCalibrated &&
                !Double.isNaN(targetZInches)) {

            double distanceError =
                    targetZInches -
                    calibration.stopTagZInches;

            // Approach only.
            // Never automatically reverse.

            if (distanceError > 0) {

                forward = clip(
                        distanceError * DRIVE_KP,
                        0,
                        MAX_FORWARD
                );
            }
        }

        // Driver retains manual strafe control.
        double strafe = gamepad1.left_stick_x;

        // Driver can manually override automatic rotation.
        if (Math.abs(gamepad1.right_stick_x) >
                DRIVE_DEADBAND) {

            turn = gamepad1.right_stick_x;
        }

        robotHardware.mecanumDrive(
                forward,
                strafe,
                turn
        );

        telemetry.addData(
                "Auto Hive",
                "ACTIVE"
        );

        telemetry.addData(
                "Auto Forward",
                "%.2f",
                forward
        );

        telemetry.addData(
                "Auto Turn",
                "%.2f",
                turn
        );

        telemetry.addData(
                "Distance Calibration",
                distanceCalibrated ? "READY" : "NOT SET"
        );
    }

    // ==========================================
    // MAIN TELEOP LOOP
    // ==========================================

    @Override
    public void loop() {

        // ======================================
        // 1. AUTOMATIC MODE
        // ======================================

        updateAutoToggle();

        // ======================================
        // 2. LIMELIGHT
        // ======================================

        updateLimelight();

        // ======================================
        // 3. MECANUM DRIVE
        // ======================================

        if (autoHiveEnabled) {

            updateAutomaticHiveApproach();

        } else {

            // Original driver-controlled mecanum drive.

            robotHardware.mecanumDrive(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x
            );
        }

        // ======================================
        // 4. INTAKE AND LAUNCHER
        // ======================================


        // if left trigger is pressed then put windmill power to -1

        if (gamepad1.left_bumper) {
            robotHardware.windmillServo.setPower(-1);
        }


        robotHardware.intakePower =
                gamepad1.right_trigger -
                        gamepad1.left_trigger;

        robotHardware.launch(gamepad1);

        // Keep intake commands within valid power limits.

        robotHardware.intakePower = clip(
                robotHardware.intakePower,
                -1.0,
                1.0
        );

        robotHardware.intake.setPower(
                robotHardware.intakePower
        );

        robotHardware.leftIntakeServo.setPower(
                robotHardware.intakePower
        );

        robotHardware.rightIntakeServo.setPower(
                robotHardware.intakePower
        );

        // ======================================
        // 5. LIMELIGHT TELEMETRY
        // ======================================

        telemetry.addData(
                "Alliance",
                selectedAlliance
        );

        telemetry.addData(
                "AprilTag Pipeline",
                correctPipeline ? "ACTIVE" : "WRONG PIPELINE"
        );

        telemetry.addData(
                "Auto Hive",
                autoHiveEnabled ? "ENABLED" : "DISABLED"
        );

        if (targetVisible) {

            telemetry.addData(
                    "Hive Target",
                    "DETECTED"
            );

            telemetry.addData(
                    "AprilTag ID",
                    detectedTagID
            );

            telemetry.addData(
                    "Target Area",
                    "%.2f%%",
                    targetArea
            );

            telemetry.addData(
                    "Raw TX",
                    "%.2f degrees",
                    rawTX
            );

            telemetry.addData(
                    "Corrected TX",
                    "%.2f degrees",
                    correctedTX
            );

            telemetry.addData(
                    "Camera Distance",
                    "%.2f inches",
                    targetZInches
            );

            telemetry.addData(
                    "Alignment",
                    Math.abs(correctedTX) <= TX_TOLERANCE
                            ? "CENTERED"
                            : "ALIGNING"
            );

        } else {

            telemetry.addData(
                    "Hive Target",
                    "NOT DETECTED"
            );
        }

        // ======================================
        // 6. ORIGINAL ROBOT TELEMETRY
        // ======================================

        telemetry.addData(
                "Left Motors",
                "LF %.2f | LB %.2f",
                robotHardware.leftFrontPower,
                robotHardware.leftBackPower
        );

        telemetry.addData(
                "Right Motors",
                "RF %.2f | RB %.2f",
                robotHardware.rightFrontPower,
                robotHardware.rightBackPower
        );

        telemetry.addData(
                "Launcher Velocity",
                "%.1f",
                robotHardware.launcher.getVelocity()
        );

        telemetry.addData(
                "Launcher Target",
                robotHardware.launcherTargetVelocity
        );

        telemetry.addData(
                "Intake Power",
                "%.2f",
                robotHardware.intakePower
        );

        telemetry.update();
    }

    // ==========================================
    // STOP
    // ==========================================

    @Override
    public void stop() {

        if (limelight != null) {

            limelight.stop();
        }

        if (robotHardware != null) {

            robotHardware.mecanumDrive(0, 0, 0);

            robotHardware.launcher.setVelocity(0);

            robotHardware.intake.setPower(0);

            robotHardware.leftIntakeServo.setPower(0);

            robotHardware.rightIntakeServo.setPower(0);

            robotHardware.windmillServo.setPower(0);
        }
    }
}
