package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

@Config
@TeleOp
public class MotorTest extends LinearOpMode {

    DcMotorEx m;
    public static String port = "";
    public static double power = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        m = hardwareMap.get(DcMotorEx.class, port);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        MotorConfigurationType motorConfigurationType = m.getMotorType().clone();
        motorConfigurationType.setAchieveableMaxRPMFraction(1.0);
        m.setMotorType(motorConfigurationType);

        waitForStart();

        while (opModeIsActive()){

            m.setPower(power);

            telemetry.addData("vel", m.getVelocity());
            telemetry.update();
        }

    }
}
