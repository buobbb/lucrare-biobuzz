package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Hardware;

@Config
public class Hood {

    Servo s;
    public static double initPos = 0.6, minPos = 0, maxPos = 0.64;

    public Hood(HardwareMap hardwareMap){

        s = hardwareMap.get(Servo.class, Hardware.HOOD);
        s.setPosition(initPos);

    }

    public void setPosition(double pos){
        pos = Math.max(Math.min(pos, minPos), maxPos);
        s.setPosition(pos);
    }

}
