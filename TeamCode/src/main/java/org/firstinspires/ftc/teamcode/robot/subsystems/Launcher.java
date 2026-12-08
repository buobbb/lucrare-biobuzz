package org.firstinspires.ftc.teamcode.robot.subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.Hardware;
import org.firstinspires.ftc.teamcode.utils.PIDController;

@Config
public class Launcher {

    DcMotorEx m1, m2;
    PIDController pidController;
    public static double kP = 0.002, kD = 0.0001, kV = 0.00048;
    public static boolean reverseMotor1 = true, reverseMotor2 = false;
    public double targetVelocity = 0, currentVelocity = 0;
    public static int reverseEncoder = 1;
    public static int reverseError = -1;
    boolean pidOn = false;
    public double pidPower = 0;
    public static double errorInVel = 20;

    public static double filterValue = 1;

    public static double nominalVoltage = 12;

    public static double currentAlert = 1.4;


    public Launcher(HardwareMap hardwareMap){


        m1 = hardwareMap.get(DcMotorEx.class, Hardware.LAUNCHER1);
        m1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m1.setDirection(reverseMotor1 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m1.setCurrentAlert(currentAlert, CurrentUnit.AMPS);

        m2 = hardwareMap.get(DcMotorEx.class, Hardware.LAUNCHER2);
        m2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m2.setDirection(reverseMotor2 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m2.setCurrentAlert(currentAlert, CurrentUnit.AMPS);
        pidController = new PIDController(kP, 0, kD);
    }


    public void update(double robotVoltage){
        if(!pidOn) return;
        if (pidController.kp != kP) pidController.kp = kP;
        if (pidController.kd != kD) pidController.kd = kD;  

        currentVelocity = m1.getVelocity() * reverseEncoder;

        double error = (targetVelocity - currentVelocity) * reverseError;
        double ff = kV * targetVelocity;

        pidPower = pidController.calculate(0, error);
        double voltageComp = nominalVoltage / robotVoltage;

        double power = (ff + pidPower) * voltageComp;

        setPower(-power);

    }


    public void updateBangBang(double targetVelocity){
        currentVelocity = m1.getVelocity();

        if(currentVelocity < targetVelocity){
            setPower(0.67);
        }
        else if(currentVelocity > targetVelocity){
            setPower(0);
        }
    }

    public double getCurrentVel(){
        return m1.getVelocity();
    }

    public boolean spike(){
        return m1.isOverCurrent() && m2.isOverCurrent();
    }

    public void setPower(double power){
        m1.setPower(power);
        m2.setPower(power);
    }

    public void setTargetVelocity(double targetVelocity){
        pidOn = true;
        this.targetVelocity = targetVelocity;
    }

    public void stop(){
        pidOn = false;
        setPower(0);
    }

    public boolean isAtTargetVelocity(){
        return Math.abs(targetVelocity - currentVelocity) < errorInVel;
    }

    public boolean isAtTargetVelocity(double error){
        return Math.abs(targetVelocity - currentVelocity) < error;
    }

}
