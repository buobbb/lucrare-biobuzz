package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Laser;
import org.firstinspires.ftc.teamcode.robot.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.robot.subsystems.LauncherBun;
import org.firstinspires.ftc.teamcode.utils.StickyGamepad;

@Config
@TeleOp
public class IntakeTest extends LinearOpMode {

    Intake intake;
    LauncherBun launcher;
    StickyGamepad g;
    public Laser l1, l2, l3, l4;
    VoltageSensor vs;
    public static double vel = 0;
    public static double laserTime = 200;
    ElapsedTime timer;

    @Override
    public void runOpMode() throws InterruptedException {
        intake = new Intake(hardwareMap);
        l1 = new Laser(hardwareMap, 1);
        l2 = new Laser(hardwareMap, 2);
        l3 = new Laser(hardwareMap, 3);
        l4 = new Laser(hardwareMap, 4);
        timer = new ElapsedTime();
        vs = hardwareMap.voltageSensor.iterator().next();
        launcher = new LauncherBun(hardwareMap);
        g = new StickyGamepad(gamepad1, this);

        waitForStart();

        while (opModeIsActive()){

            g.update();
            launcher.update(vs.getVoltage());

            if(g.right_bumper){
                if(intake.cs != Intake.STATES.IDLE) intake.stop();
                else intake.collect();
            }

            if(g.left_bumper){
                collect();
            }

            launcher.setTargetVelocity(vel);
            updateCollectSM();

        }
    }

    public void collect(){
        if(collectState != 0) {
            collectState = 0;
            intake.stop();
            return;
        }
        collectState = 1;
        intake.collect();
    }

    public void stopCollect(){
        collectState = 0;
        intake.stopIntake();
    }

    int collectState = 0;
    boolean ft = true;
    void updateCollectSM(){

        switch (collectState){

            case 0:
                break;

            case 1:
                if(l4.isTrue()) {
                    collectState++;
                    timer.reset();
                }
                break;

            case 2:
                if(ft){
                    if(timer.milliseconds() > laserTime){
                        ft = false;
                    }
                }
                else{
                    if(l3.isTrue()) {
                        collectState++;

                        ft = true;
                        timer.reset();
                    }
                }
                break;

            case 3:
                if(ft){
                    if(timer.milliseconds() > laserTime){
                        ft = false;
                    }
                }
                else{
                    if(l2.isTrue()) {
                        collectState++;
                        ft = true;
                        intake.stopTransfer();
                        timer.reset();
                    }
                }
                break;

            case 4:
                if(ft){
                    if(timer.milliseconds() > laserTime){
                        ft = false;
                    }
                }
                else{
                    if(l1.isTrue()) {
                        stopCollect();
                        ft = true;
                    }
                }
                break;
        }

    }

}
