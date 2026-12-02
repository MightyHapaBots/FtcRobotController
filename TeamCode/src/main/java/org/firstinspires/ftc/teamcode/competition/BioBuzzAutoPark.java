package org.firstinspires.ftc.teamcode.competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.util.RobotHardware;

@Autonomous(name = "BioBuzzAutoPark", group = "Competition")
public class BioBuzzAutoPark extends LinearOpMode {

    private RobotHardware robotHardware;

    @Override
    public void runOpMode() {
        robotHardware = new RobotHardware(hardwareMap);

        telemetry.addData("Status", "Initialized for BioBuzz");
        telemetry.update();

        // Wait for the driver to press PLAY
        waitForStart();

        if (opModeIsActive()) {
            // TODO for certain amount of time run mecanum drive forward
            long startTime = System.currentTimeMillis();
            while (opModeIsActive() && System.currentTimeMillis() - startTime < 1000) {
                robotHardware.mecanumDrive(0.25, 0, 0);
            }
        }
    }
}


