package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Hardware;

@Config
public class Laser {

    DigitalChannel laserInput;

    public Laser(HardwareMap hardwareMap, int index) {
        switch (index){
            case 1:
                laserInput = hardwareMap.get(DigitalChannel.class, Hardware.LASER1);
                break;
            case 2:
                laserInput = hardwareMap.get(DigitalChannel.class, Hardware.LASER2);
                break;
            case 3:
                laserInput = hardwareMap.get(DigitalChannel.class, Hardware.LASER3);
                break;
            case 4:
                laserInput = hardwareMap.get(DigitalChannel.class, Hardware.LASER4);
                break;
        }
        laserInput.setMode(DigitalChannel.Mode.INPUT);
    }

    public boolean isTrue(){
        return laserInput.getState();
    }

}
