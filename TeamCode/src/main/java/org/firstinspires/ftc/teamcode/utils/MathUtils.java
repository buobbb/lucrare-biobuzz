package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;

@Config
public class MathUtils {

    public static double pisu = 1125, pisuHood = 0.1367396;

    public static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

    public static double wrapAngle(double angle){
        while(angle > Math.PI) angle -= 2*Math.PI;
        while(angle < -Math.PI) angle += 2*Math.PI;
        return angle;
    }

    public static double calculateFlywheelVelocity(double x){
        return MathUtils.clamp((0.0885457 * x * x + 1.94737 * x + pisu), 1340, 1700);
    }

    public static double calculatePitchPos(double x){
        return MathUtils.clamp(0.00332155 * x + pisuHood, 0.31, 0.423505);
    }

    public static double degreesToServoOffset(double degrees) {
        return (degrees / 180) * 0.425;
    }

}

