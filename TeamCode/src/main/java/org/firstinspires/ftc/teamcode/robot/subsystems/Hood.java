package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Hardware;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

@Config
public class Hood {

    Servo s;
    public static double initPos = 0.375 , minPos = 0, maxPos = 0.74;

    public Hood(HardwareMap hardwareMap){
        s = hardwareMap.get(Servo.class, Hardware.HOOD);
    }


    public void setPosition(double pos){
        pos = MathUtils.clamp(pos, minPos, maxPos);
        s.setPosition(pos);
    }

}
