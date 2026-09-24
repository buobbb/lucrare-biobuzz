package org.firstinspires.ftc.teamcode.robot.subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.Hardware;
import org.firstinspires.ftc.teamcode.utils.LowPassFilter;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.utils.PIDController;

@Config
public class Launcher {

    DcMotorEx right, left;
    PIDController pidController;
    LowPassFilter filter;
    public static double kP = 0.01, kD = 0, kV = 0.00045;
    public static boolean reverseMotorLeft = false;
    public static boolean reverseMotorRight = true;
    public double targetVelocity = 0, currentVelocity = 0;
    boolean pidOn = false;
    public double pidPower = 0;
    public static double errorInVel = 25;

    public static double filterValue = 0.7;

    public static double nominalVoltage = 12;

    public static double currentAlert = 1.4;


    public Launcher(HardwareMap hardwareMap){

        left = hardwareMap.get(DcMotorEx.class, Hardware.LAUNCHER_LEFT);
        left.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        left.setDirection(reverseMotorLeft ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        right = hardwareMap.get(DcMotorEx.class, Hardware.LAUNCHER_RIGHT);
        right.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setDirection(reverseMotorRight ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        pidController = new PIDController(kP, 0, kD);

        left.setCurrentAlert(currentAlert, CurrentUnit.AMPS);
        right.setCurrentAlert(currentAlert, CurrentUnit.AMPS);

        filter = new LowPassFilter(filterValue, 0);
    }


    public void update(double robotVoltage){
        if(!pidOn) return;

        currentVelocity = filter.getValue(-left.getVelocity());

        double error = -targetVelocity + currentVelocity;
        double ff = kV * targetVelocity;

        pidPower = pidController.calculate(0, error);
        double voltageComp = nominalVoltage / robotVoltage;

        double power = (ff + pidPower);
        power = MathUtils.clamp(power, -1, 1);

        setPower(power * voltageComp);

    }

    public void updateTuning(double voltage){
        if(!pidOn) return;
        if (pidController.kp != kP) pidController.kp = kP;
        if (pidController.kd != kD) pidController.kd = kD;

        currentVelocity = filter.getValue(-left.getVelocity());

        double error = -targetVelocity + currentVelocity;
        double ff = kV * targetVelocity;

        pidPower = pidController.calculate(0, error);
        double voltageComp = nominalVoltage / voltage;

        double power = (ff + pidPower);
        power = MathUtils.clamp(power, -1, 1);

        setPower(power * voltageComp);
    }

    public void updateBangBang(double targetVelocity){
        currentVelocity = -left.getVelocity();

        if(currentVelocity < targetVelocity){
            setPower(0.67);
        }
        else if(currentVelocity > targetVelocity){
            setPower(0);
        }
    }

    public boolean spike(){
        return left.isOverCurrent() && right.isOverCurrent();
    }

    public void setPower(double power){
        right.setPower(power);
        left.setPower(power);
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
