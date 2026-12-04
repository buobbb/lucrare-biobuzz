package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.robot.subsystems.LauncherBun;
import org.firstinspires.ftc.teamcode.utils.StickyGamepad;

@Config
@TeleOp
public class LauncherTest extends LinearOpMode {
    LauncherBun launcher;
    Intake intake;
    StickyGamepad g;
    VoltageSensor vs;
    public static double targetVelocity = 0;

    @Override
    public void runOpMode() throws InterruptedException {

        intake = new Intake(hardwareMap);
        g = new StickyGamepad(gamepad1, this);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        launcher = new LauncherBun(hardwareMap);
        vs = hardwareMap.voltageSensor.iterator().next();

        waitForStart();

        while (opModeIsActive()){

            g.update();

            if(g.right_bumper){
                if(intake.cs != Intake.STATES.IDLE) intake.stop();
                else intake.collect();
            }

            launcher.setTargetVelocity(targetVelocity);

            launcher.update(vs.getVoltage());


            telemetry.addData("current vel", launcher.getCurrentVel());
            telemetry.addData("target vel", targetVelocity);
            telemetry.update();
        }
    }
}
