package org.firstinspires.ftc.teamcode.robot.subsystems;


import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Hardware;

public class Turret {

    Servo s1, s2;

    public Turret(HardwareMap hardwareMap){
        s1 = hardwareMap.get(Servo.class, Hardware.TURRET_1);
        s2 = hardwareMap.get(Servo.class, Hardware.TURRET_2);
    }

    public void setPosition(double pos){
        s1.setPosition(pos);
        s2.setPosition(pos);
    }

}
