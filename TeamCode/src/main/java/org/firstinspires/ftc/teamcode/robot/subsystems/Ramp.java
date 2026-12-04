package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Hardware;


@Config
public class Ramp {

    Servo s;
    public static double closedPos = 0, extendPos = 0.65;

    public enum STATES{
        EXTENDED, CLOSED
    }
    public STATES cs = STATES.CLOSED;

    public Ramp(HardwareMap hardwareMap){
        s = hardwareMap.get(Servo.class, Hardware.RAMP);

    }

    public void init(){
        s.setPosition(closedPos);
    }


    public void extend(){
        s.setPosition(extendPos);
        cs = STATES.EXTENDED;
    }

    public void close(){
        s.setPosition(closedPos);
        cs = STATES.CLOSED;
    }
}
