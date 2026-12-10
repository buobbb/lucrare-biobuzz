package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Hardware;


@Config
public class Stopper {

    Servo s;
    public static double openPos = 0.75;
    public static double closePos = 0.13;

    public enum STATES{
        OPEN, CLOSED
    }
    public STATES cs = STATES.CLOSED;

    public Stopper(HardwareMap hardwareMap){
        s = hardwareMap.get(Servo.class, Hardware.STOPPER);

    }

    public void init(){
        s.setPosition(openPos);
        cs = STATES.OPEN;
    }

    public void open(){
        s.setPosition(openPos);
        cs = STATES.OPEN;
    }

    public void close(){
        s.setPosition(closePos);
        cs = STATES.CLOSED;
    }

}
