package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Hardware;


@Config
public class Ramp {

    Servo s1, s2;
    public static double closedPos = 0, extendPos = 0.65;

    public enum STATES{
        EXTENDED, CLOSED
    }
    public STATES cs = STATES.CLOSED;

    public Ramp(HardwareMap hardwareMap){
        s1 = hardwareMap.get(Servo.class, Hardware.RAMP1);
        s2 = hardwareMap.get(Servo.class, Hardware.RAMP2);

    }

    public void init(){
        s1.setPosition(closedPos);
        s2.setPosition(closedPos);
    }


    public void extend(){
        s1.setPosition(extendPos);
        s2.setPosition(extendPos);
        cs = STATES.EXTENDED;
    }

    public void close(){
        s1.setPosition(closedPos);
        s2.setPosition(closedPos);
        cs = STATES.CLOSED;
    }
}
