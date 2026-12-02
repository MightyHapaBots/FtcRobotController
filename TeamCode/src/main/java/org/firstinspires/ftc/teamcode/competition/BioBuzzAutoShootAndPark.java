package org.firstinspires.ftc.teamcode.competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "BioBuzzAutoShootAndPark", group = "Competition")
public class BioBuzzAutoShootAndPark extends LinearOpMode {

    // Hardware declarations
    private DcMotor leftDrive;
    private DcMotor rightDrive;
    private DcMotorEx flywheel;
    private DcMotor feeder;

    @Override
    public void runOpMode() {
        // 1. Initialize hardware from your Robot Configuration
        leftDrive = hardwareMap.get(DcMotor.class, "left_drive");
        rightDrive = hardwareMap.get(DcMotor.class, "right_drive");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        feeder = hardwareMap.get(DcMotor.class, "feeder");

        // 2. Reverse one side of the drivetrain so both sides move forward together
        leftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        // Set flywheel to use encoder velocity control
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addData("Status", "Initialized for BioBuzz");
        telemetry.update();

        // Wait for the driver to press PLAY
        waitForStart();

        if (opModeIsActive()) {
            // Step 1: Drive forward for 1.5 seconds at 50% power
            drive(0.5, 0.5);
            sleep(1500);
            drive(0.0, 0.0);

            // Step 2: Spin up flywheel to target velocity and feed
            double targetVelocity = 1500.0; // Ticks per second (tune for your bot)
            flywheel.setVelocity(targetVelocity);

            // Wait until flywheel reaches speed before feeding
            while (opModeIsActive() && Math.abs(flywheel.getVelocity() - targetVelocity) > 50) {
                telemetry.addData("Flywheel Velocity", flywheel.getVelocity());
                telemetry.update();
            }

            // Run feeder for 2 seconds
            feeder.setPower(0.8);
            sleep(2000);

            // Step 3: Turn off all motors safely
            feeder.setPower(0.0);
            flywheel.setVelocity(0.0);
        }
    }

    private void drive(double leftPower, double rightPower) {
        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);
    }
}


