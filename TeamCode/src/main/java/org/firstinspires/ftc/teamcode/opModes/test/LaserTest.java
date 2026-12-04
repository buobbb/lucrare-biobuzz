package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.subsystems.Laser;

@Config
@TeleOp
public class LaserTest extends LinearOpMode {

    Laser laser;
    public static int index = 1;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        laser = new Laser(hardwareMap, index);

        waitForStart();

        while (opModeIsActive()){

            telemetry.addData("isTrue", laser.isTrue());
            telemetry.update();

        }
    }
}
