package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Hardware;

@Config
public class Intake {

    DcMotorEx m1, m2;

    public enum STATES{
        IDLE,
        COLLECTING,
        REVERSING
    }
    public STATES cs = STATES.IDLE;
    public static double feedShooterSpeed = 0.8;
    public static double feedShooterSpeedFar = 0.8;

    public static boolean reversed1 = false;
    public static boolean reversed2 = true;

    public Intake(HardwareMap hardwareMap){

        m1 = hardwareMap.get(DcMotorEx.class, Hardware.INTAKE_1);
        m1.setDirection(reversed1 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        m2 = hardwareMap.get(DcMotorEx.class, Hardware.INTAKE_2);
        m2.setDirection(reversed2 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

    }

    public void collect(){
        m1.setPower(1);
        m2.setPower(1);
        cs = STATES.COLLECTING;
    }

    public void feedShooter(){
        m1.setPower(feedShooterSpeed);
        m2.setPower(feedShooterSpeed);
        cs = STATES.COLLECTING;
    }

    public void feedShooterFar(){
        m1.setPower(1);
        m2.setPower(feedShooterSpeedFar);
        cs = STATES.COLLECTING;
    }

    public void reverse(){
        m1.setPower(-1);
        m2.setPower(-1);
        cs = STATES.REVERSING;
    }

    public void stop(){
        m1.setPower(0);
        m2.setPower(0);
        cs = STATES.IDLE;
    }

    public void stopTransfer(){
        m2.setPower(0);
    }

    public void stopIntake(){
        m1.setPower(0);
        cs = STATES.IDLE;
    }

    public void setPower(double power){
        m1.setPower(power);
        m2.setPower(power);
        if(power == 0) cs = STATES.IDLE;
        else cs = STATES.COLLECTING;
    }

    public DcMotorSimple.Direction getDirectionM1() {
        return m1.getDirection();
    }

}
