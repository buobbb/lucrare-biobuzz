package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
@TeleOp
public class MotorEncoderTest extends LinearOpMode {

    DcMotorEx encoder;
    public static String port = "";

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        encoder = hardwareMap.get(DcMotorEx.class, port);

        waitForStart();

        while (opModeIsActive()){

            telemetry.addData("encoder position", encoder.getCurrentPosition());
            telemetry.update();

        }
    }
}
