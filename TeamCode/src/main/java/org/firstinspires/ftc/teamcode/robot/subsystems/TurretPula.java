package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Hardware;

public class TurretPula {

    Servo s1, s2;

    public TurretPula(HardwareMap hardwareMap){
        s1 = hardwareMap.get(Servo.class, Hardware.TURRET_SERVO1);
        s2 = hardwareMap.get(Servo.class, Hardware.TURRET_SERVO2);
    }

    public void goToPos(double pos){
        s1.setPosition(pos);
        s2.setPosition(pos);
    }

}
