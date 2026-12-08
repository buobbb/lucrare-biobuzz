package org.firstinspires.ftc.teamcode.opModes.main;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.Coordinates;
import org.firstinspires.ftc.teamcode.robot.robot_systems.RobotSystems;
import org.firstinspires.ftc.teamcode.robot.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.utils.StickyGamepad;

@Config
@TeleOp
public class MainTeleOp extends LinearOpMode {

    RobotSystems robot;
    StickyGamepad g;
    boolean ft = true;
    public static int timeToRumble = 500;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotSystems(hardwareMap);
        g = new StickyGamepad(gamepad1, this);

        while (opModeInInit()){
            robot.blob.odo.setPose(Coordinates.zeroPose);
            robot.blob.odo.update();
        }

        waitForStart();

        robot.init();

        while (opModeIsActive()){

            robot.update();
            robot.drive(gamepad1);
            g.update();

            if(g.right_bumper){
                robot.collect();
            }

            if(g.right_stick_button) {
                if(robot.ramp.cs == Ramp.STATES.EXTENDED) robot.ramp.close();
                else robot.ramp.extend();
            }

            if(g.dpad_right) robot.teleopOffset -= 2;
            if(g.dpad_left) robot.teleopOffset += 2;
            if(g.dpad_up) robot.teleopLauncherFunny += 0.01;
            if(g.dpad_down) robot.teleopLauncherFunny -= 0.01;

            if(gamepad1.left_trigger > 0.1) robot.blob.odo.setPose(Coordinates.zeroPose);

            if(g.left_bumper) robot.shoot();

            if(robot.rumble){
                gamepad1.rumble(timeToRumble);
                robot.rumble = false;
            }



        }
    }
}
