package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.subsystems.Stopper;

@Config
@TeleOp
public class StopperTest extends LinearOpMode {

    Stopper s;
    public static boolean open = true;

    @Override
    public void runOpMode() throws InterruptedException {
        s = new Stopper(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {

            if(open) s.open();
            else s.close();

        }
    }

}
