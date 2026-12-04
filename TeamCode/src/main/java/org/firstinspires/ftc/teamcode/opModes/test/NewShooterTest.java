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
public class NewShooterTest extends LinearOpMode {

    StickyGamepad g;
    LauncherBun launcher;
    VoltageSensor vs;
    Intake intake;
    double vel = 1500;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        g = new StickyGamepad(gamepad1, this);
        launcher = new LauncherBun(hardwareMap);
        intake = new Intake(hardwareMap);
        vs = hardwareMap.voltageSensor.iterator().next();

        waitForStart();

        while (opModeIsActive()){

            launcher.update(vs.getVoltage());
            g.update();

            if(g.dpad_up) vel += 100;
            if(g.dpad_down) vel -= 100;

            if(g.right_bumper){
                if(intake.cs != Intake.STATES.IDLE) intake.stop();
                else intake.collect();
            }

            if(g.left_bumper){
                launcher.setTargetVelocity(vel);
            }

            if(g.b) launcher.stop();

            telemetry.addData("launcher velocity", vel);
            telemetry.addData("toggle intake", "right bumper");
            telemetry.addData("stop launcher", "cerc");
            telemetry.addData("start launcher", "left bumper");
            telemetry.addData("modify vel", "dpad up/down");
            telemetry.update();
        }
    }
}
