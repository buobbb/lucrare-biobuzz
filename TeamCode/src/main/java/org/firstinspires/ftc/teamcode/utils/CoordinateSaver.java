package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.geometry.Pose;

public class CoordinateSaver {

    public static CoordinateSaver instance;
    public static CoordinateSaver getInstance() {
        if(instance == null){
            instance = new CoordinateSaver();
        }
        return instance;
    }

    public Pose endPoseAuto = new Pose(0, 0, 0);

}
