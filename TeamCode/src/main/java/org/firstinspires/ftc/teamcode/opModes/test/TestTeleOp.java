package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.blob.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.Coordinates;
import org.firstinspires.ftc.teamcode.robot.robot_systems.RobotSystems;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.robot.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.utils.StickyGamepad;

@Config
@TeleOp
public class TestTeleOp extends LinearOpMode {

    RobotSystems robot;
    StickyGamepad g;
    boolean rightTriggerPressed = false;
    boolean ft = true;
    ElapsedTime timer, timer2, timer3, loopTimer;
    public static double funnyTimer = 200;
    public static int timeToRumble = 400;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotSystems(hardwareMap);
        g = new StickyGamepad(gamepad1, this);
        timer = new ElapsedTime();
        timer2 = new ElapsedTime();
        timer3 = new ElapsedTime();
        loopTimer = new ElapsedTime();

        while (opModeInInit()){
            robot.blob.odo.setPose(Coordinates.zeroPose);
            robot.blob.odo.update();
        }

        waitForStart();

        robot.init();

        while (opModeIsActive()){

            loopTimer.reset();

            robot.update();
            robot.drive(gamepad1);
            g.update();

            if(g.right_bumper){
                robot.collect();
            }

//            if(g.y) robot.setHoodPos();
            if(g.right_stick_button) {
                if(robot.ramp.cs == Ramp.STATES.EXTENDED) robot.ramp.close();
                else robot.ramp.extend();
            }

            if(g.dpad_right) robot.teleopOffset -= 2;
            if(g.dpad_left) robot.teleopOffset += 2;
            if(g.dpad_up) robot.teleopLauncherFunny += 0.01;
            if(g.dpad_down) robot.teleopLauncherFunny -= 0.01;
            if(g.x) robot.hoodPos -= 0.01;
            if(g.b) robot.hoodPos += 0.01;

            if(gamepad1.left_trigger > 0.1) robot.blob.odo.setPose(Coordinates.zeroPose);
            if(g.a) robot.somEnabled = !robot.somEnabled;

//            if(gamepad1.left_bumper){
//                if(ft){
//                    if(robot.intake.cs != Intake.STATES.IDLE) robot.stopCollect();
//                    ft = false;
//                }
//                else{
//
//                        if(robot.stopper.cs != Stopper.STATES.OPEN) {
//                            robot.stopper.open();
//                            timer.reset();
//                        }
//                        if(robot.intake.cs != Intake.STATES.COLLECTING) {
//                            if(timer.milliseconds() > funnyTimer){
//                                robot.hoodZenk = true;
//                                if(robot.distance > 70) robot.intake.feedShooterFar();
//                                else robot.intake.feedShooter();
//                            }
//                        }
//                        rightTriggerPressed = true;
//
//                }
//
//            }
//            else {
//                if (robot.stopper.cs != Stopper.STATES.CLOSED) robot.stopper.close();
//                if(rightTriggerPressed){
//                    robot.intake.stop();
//                    rightTriggerPressed = false;
//                    ft = true;
//                    robot.hoodZenk = false;
//                    robot.setHoodPos();
//                }
//            }

            if(g.left_bumper) robot.shoot();

            if(robot.rumble){
                gamepad1.rumble(timeToRumble);
                robot.rumble = false;
            }

            telemetry.addData("looptime", 1000 / loopTimer.milliseconds() + " hz");
            telemetry.addData("robotX", robot.blob.odo.getX());
            telemetry.addData("robotY", robot.blob.odo.getY());
            telemetry.addData("robotH", robot.blob.odo.getHeading());
            telemetry.addData("distance", robot.distance);
            telemetry.addData("launcher current vel", robot.launcher.currentVelocity);
            telemetry.addData("launcher target vel", robot.launcher.targetVelocity);
            telemetry.addData("robot vel", Math.hypot(robot.som.vx, robot.som.vy));
            telemetry.update();


        }
    }
}
