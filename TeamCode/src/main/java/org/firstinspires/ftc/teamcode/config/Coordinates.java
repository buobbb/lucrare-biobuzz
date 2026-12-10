package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;
import com.blob.Blob;
import com.blob.geometry.Pose;

@Config
public class Coordinates {

    //GOAL
//    public static double GOAL_A_X = 55.64; //A -> first UPPER-FACED cell, B -> first LOWER-FACED cell
//    public static double GOAL_A_Y = 50; //41.5
    public static double GOAL_A_X = 57.8;
    public static double GOAL_A_Y = 56.2;


    public static double GOAL_B_X = 57.8;
    public static double GOAL_B_Y = 83; //75.85

    //START POSE
    public static double START_POSE_UP_CELL_X = 32.75;
    public static double START_POSE_UP_CELL_Y = 5.7;
    public static double START_POSE_UP_CELL_H = 180;
    public static double START_POSE_DOWN_CELL_X = 0;
    public static double START_POSE_DOWN_CELL_Y = 0;
    public static double ZERO_POSE_X = 6.2;
    public static double ZERO_POSE_Y = 6.2;
    public static Pose zeroPose = new Pose(ZERO_POSE_X, ZERO_POSE_Y);
    public static Pose startAPose = new Pose(START_POSE_UP_CELL_X, START_POSE_UP_CELL_Y, Blob.toBlobHeading(Math.toRadians(START_POSE_UP_CELL_H)));

    //FIELD DELIMITERS
    public static double SWITCH_GOAL_Y = 72;
    public static double SWITCH_CORNER_RIGHT_A_X = 80;
    public static double SWITCH_CORNER_LEFT_A_X = -1000;
    public static double SWITCH_CORNER_RIGHT_B_X = -1000;
    public static double SWITCH_CORNER_LEFT_B_X = 88.4;


    //RESET POSE
    public static double RESET_POSE_X = 0;
    public static double RESET_POSE_Y = 0;

}
