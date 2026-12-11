package org.firstinspires.ftc.teamcode.opModes.test;

import org.firstinspires.ftc.teamcode.robot.subsystems.TurretPula;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Config
@TeleOp
public class TestTurretServo extends LinearOpMode{

    TurretPula turret;
    public static double angle = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        turret = new TurretPula(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            
            double targetAngle = MathUtils.wrapAngle(Math.toRadians(angle));
            targetAngle = Math.toDegrees(targetAngle);
            targetAngle = MathUtils.clamp(targetAngle, -180, 180);
            targetAngle = 0.5 + MathUtils.degreesToServoOffset(targetAngle);
            targetAngle = MathUtils.clamp(targetAngle, 0, 1);

            turret.goToPos(targetAngle);

        }

    }

}
