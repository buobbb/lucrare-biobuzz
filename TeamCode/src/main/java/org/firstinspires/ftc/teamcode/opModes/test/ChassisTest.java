package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.config.Config;
import com.blob.Blob;
import com.blob.BlobParams;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.blob.BlobConfig;

@Config
@TeleOp
public class ChassisTest extends LinearOpMode {

    Blob blob;
    BlobParams blobParams = BlobConfig.params();

    @Override
    public void runOpMode() throws InterruptedException {
        blob = new Blob(hardwareMap, blobParams, Blob.State.DRIVE);

        waitForStart();

        while (opModeIsActive()){

            drive(gamepad1);

            blob.update();
        }
    }


    public void drive(Gamepad gamepad1) {
        double h  = blob.odo.getHeading();
        double Fx = gamepad1.left_stick_y;
        double Fy = gamepad1.left_stick_x;
        double forward =  Fx * Math.cos(h) + Fy * Math.sin(h);
        double left    = -Fx * Math.sin(h) + Fy * Math.cos(h);
        double strafe  = -left;
        double turn    =  -gamepad1.right_stick_x;
        blob.setTargetVector(strafe, forward, turn);
    }
}
