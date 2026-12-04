package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp
public class DoubleServoTest extends LinearOpMode {

    Servo s1, s2;
    public static String servoName1 = "", servoName2 = "";
    public static double position = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        s1 = hardwareMap.get(Servo.class, servoName1);
        s2 = hardwareMap.get(Servo.class, servoName2);

        waitForStart();

        while (opModeIsActive()) {

            s1.setPosition(position);
            s2.setPosition(position);

        }
    }

}
