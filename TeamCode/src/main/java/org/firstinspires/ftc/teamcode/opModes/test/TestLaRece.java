package org.firstinspires.ftc.teamcode.opModes.test;

import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.LauncherBun;
import org.firstinspires.ftc.teamcode.robot.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.utils.StickyGamepad;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp 
@Config 
public class TestLaRece extends LinearOpMode{

    LauncherBun launcher;
    Intake intake;
    Stopper stopper;
    VoltageSensor vs;
    StickyGamepad g;

    public static double intakePower = 1;
    public static double launcherVel = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        launcher = new LauncherBun(hardwareMap);
        intake = new Intake(hardwareMap);
        stopper = new Stopper(hardwareMap);
        g = new StickyGamepad(gamepad1, this);
        vs = hardwareMap.voltageSensor.iterator().next();

        waitForStart();

        while(opModeIsActive()){

            launcher.update(vs.getVoltage());
            g.update();

            launcher.setTargetVelocity(launcherVel);

            if(g.right_bumper){
                if(intake.cs == Intake.STATES.IDLE) intake.setPower(intakePower);
                else intake.setPower(0);
            }

            if(g.b) launcher.stop();

            if(g.left_bumper){
                if(stopper.cs == Stopper.STATES.CLOSED) stopper.open();
                else stopper.close();
            }

            telemetry.addData("launcher current vel", launcher.currentVelocity);
            telemetry.addData("launcher target vel", launcher.targetVelocity);
            telemetry.update();
        }

    }



}
