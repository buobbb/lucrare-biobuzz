package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

@Config
@TeleOp
public class TurretTest extends LinearOpMode {

    Turret turret;
    public static double pos = 0.5;

    @Override
    public void runOpMode() throws InterruptedException {
        turret = new Turret(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            turret.setPosition(pos);
        }
    }
}
