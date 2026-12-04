package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp
public class ServoTest extends LinearOpMode {

    Servo s;
    public static String servoName = "s2";
    public static double position = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        s = hardwareMap.get(Servo.class, servoName);

        waitForStart();

        while (opModeIsActive()) {

            s.setPosition(position);

        }
    }

}
