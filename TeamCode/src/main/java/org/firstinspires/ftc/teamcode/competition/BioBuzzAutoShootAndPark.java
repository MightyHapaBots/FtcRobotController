package org.firstinspires.ftc.teamcode.competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.util.RobotHardware;

@Autonomous(name = "BioBuzzAutoShootAndPark", group = "Competition")
public class BioBuzzAutoShootAndPark extends LinearOpMode {

    // Hardware declarations
    private RobotHardware robotHardware;

    @Override
    public void runOpMode() {
        robotHardware = new RobotHardware(hardwareMap);

        telemetry.addData("Status", "Initialized for BioBuzz");
        telemetry.update();

        // Wait for the driver to press PLAY
        waitForStart();

        if (opModeIsActive()) {
            // Step 1: Drive forward for 1.5 seconds at 50% power

        }
    }
}



