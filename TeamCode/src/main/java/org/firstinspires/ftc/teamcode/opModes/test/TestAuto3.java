package org.firstinspires.ftc.teamcode.opModes.test;

import org.firstinspires.ftc.teamcode.config.Coordinates;
import org.firstinspires.ftc.teamcode.robot.robot_systems.RobotSystems;
import org.firstinspires.ftc.teamcode.utils.CoordinateSaver;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.blob.Blob;
import com.blob.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous
@Config
public class TestAuto3 extends LinearOpMode{

    RobotSystems r;
    CoordinateSaver csaver = CoordinateSaver.getInstance();

    ElapsedTime timer, autoTimer;
    public static double autoTime = 30;

    boolean ft = true;
    enum STATES{
        IDLE,
        PRE_PRELOAD,
        PRELOAD,
        GARDEN_FS, SHOOT_GARDEN,
        FAR_FLOWER, FAR_FLOWER_SHOOT,
        HUMAN, SHOOT_HUMAN,
        CLOSE_FLOWER, SHOOT_CLOSE_FLOWER,
        PARK
    }
    STATES cs = STATES.PRE_PRELOAD;

    public static double turretAngle1 = 70;
    public static double turretAngle2 = 10;
    public static double turretAngle3 = 8;
    public static double turretAngle4 = 160;
    public static double turretAngle5 = 160;

    public static double fsCollect1Time = 5000;
    public static double fsCollect2Time = 0;
    public static double fsCollect3Time = 0;
    public static double fsCollect4Time = 0;

    boolean enterFs = false;

    Pose gardenCollectPose, shoot1Pose,
    farFlowerPose, humanPose, shoot2Pose,
    closeFlowerPose, shoot3Pose, parkPose,
    cpFlowerClosePose, cpHumanPose;
    
    public static double gardenX = 12, gardenY = 6.5, gardenH = 180;
    public static double shoot1X = 47, shoot1Y = 123, shoot1H = 90;
    public static double farFlowerX = 47, farFlowerY = 126.75, farFlowerH = 90;
    public static double closeFlowerX = 18.7, closeFlowerY = 47.3, closeFlowerH = 180;
    public static double cpCloseFlowerX = 28.1, cpCloseFlowerY = 47.3, cpCloseFlowerH = 180;
    public static double shoot2X = 30, shoot2Y = 10, shoot2H = 90;
    public static double humanX = 9, humanY = 94.24, humanH = 90;
    public static double cpHumanX = 8.65, cpHumanY = 71.6, cpHumanH = 90;
    public static double shoot3X = 51.66, shoot3Y = 6.85, shoot3H = 100;
    public static double parkX = 20.52, parkY = 86.2, parkH = 90;

    public static double shoot1HeadingThreshold = 0.3;
    public static double extendRampThreshold = 0.5;

    public static double gardenCollectSpeed = 0.3;
    public static double flowerCollectSpeed = 0.6;
    public static double humanCollectSpeed = 0.6;
    public static double maxSpeed = 1;

    public static double timeToReadyLauncher = 1000;

    @Override
    public void runOpMode() throws InterruptedException {

        r = new RobotSystems(hardwareMap, true);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        timer = new ElapsedTime();
        autoTimer = new ElapsedTime();

        r.ramp.close();
        r.openStopper();
        r.setTurretAngle(turretAngle1);

        buildPoses();

        while(opModeInInit()){
            r.blob.odo.setPose(Coordinates.startAPose);
            r.blob.odo.update();

            telemetry.addData("Robot X", r.blob.odo.getX());
            telemetry.addData("Robot Y", r.blob.odo.getY());
            telemetry.addData("Robot H", Math.toRadians(r.blob.odo.getHeading()));
            telemetry.update();
        }


        waitForStart();

        timer.reset();
    


        while (opModeIsActive()) {

            switch (cs) {

                case PRE_PRELOAD:
                    if(timer.milliseconds() > timeToReadyLauncher){
                        cs = STATES.PRELOAD;
                        r.shoot();
                    }
                    break;
                
                case PRELOAD:
                    if(ft){
                        if(!r.shooting){
                            r.blob.maxPower = gardenCollectSpeed;
                            r.blob.setTargetPosition(gardenCollectPose);
                            r.collect();
                            ft = false;
                        }
                    }
                    else{
                        if(!r.collecting && r.blob.inPosition()){
                            cs = STATES.SHOOT_GARDEN;
                            r.blob.maxPower = maxSpeed;
                            r.blob.setTargetPosition(shoot1Pose, shoot1HeadingThreshold);
                            r.setTurretAngle(turretAngle2);
                            ft = true;
                        }
                    }
                    break;

                case GARDEN_FS:
                    if(ft){
                        if(!r.collecting && r.blob.inPosition()){
                            ft = false;
                        }
                        else if(timer.milliseconds() > fsCollect1Time){
                            enterFs = true;
                            ft = false;
                        }
                    }
                    else{
                        r.stopCollect();
                        cs = STATES.SHOOT_GARDEN;
                        r.blob.maxPower = maxSpeed;
                        r.blob.setTargetPosition(shoot2Pose);
                        r.setTurretAngle(turretAngle2);
                        ft = true;
                    }
                    break;

                case SHOOT_GARDEN:
                    if(ft){
                        if(r.blob.progress >= extendRampThreshold){
                            r.ramp.extend();
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.inPosition()){
                            r.shoot();
                            cs = STATES.FAR_FLOWER;
                            ft = true;
                        }
                    }
                    break;

                case FAR_FLOWER:
                    if(ft){
                        if(!r.shooting){
                            r.blob.maxPower = flowerCollectSpeed;
                            r.blob.setTargetPosition(farFlowerPose);
                            r.setTurretAngle(turretAngle3);
                            r.collect();
                            ft = false;
                        }
                    }
                    else{
                        if(!r.collecting && r.blob.inPosition()){
                            ft = true;
                            cs = STATES.FAR_FLOWER_SHOOT;
                            timer.reset();
                        }
                    }
                    break;

                case FAR_FLOWER_SHOOT:
                    if(ft){
                        if(timer.milliseconds() > 200){
                            r.shoot();
                            ft = false;
                        }
                    }
                    else{
                        if(!r.shooting){
                            r.ramp.close();
                            r.blob.maxPower = maxSpeed;
                            r.blob.setTargetPosition(cpFlowerClosePose);
                            ft = true;
                            cs = STATES.CLOSE_FLOWER;
                        }
                    }
                    break;

                case CLOSE_FLOWER:
                    if(ft){
                        if(r.blob.inPosition()){
                            r.setTurretAngle(turretAngle4);
                            r.ramp.extend();
                            r.blob.maxPower = flowerCollectSpeed;
                            r.blob.setTargetPosition(closeFlowerPose);
                            ft = false;
                            r.collect();
                        }
                    }
                    else{
                        if(!r.collecting && r.blob.inPosition()){
                            r.ramp.close();
                            r.blob.maxPower = maxSpeed;
                            r.blob.setTargetPosition(shoot3Pose);
                            ft = true;
                            cs = STATES.SHOOT_CLOSE_FLOWER;
                        }
                    }
                    break;

                case SHOOT_CLOSE_FLOWER:
                    if(ft){
                        if(r.blob.inPosition()){
                            r.shoot();
                            ft = false;
                        }
                    }
                    else{
                        if(!r.shooting){
                            r.blob.setTargetPosition(cpHumanPose);
                            ft = true;
                            cs = STATES.HUMAN;
                        }
                    }
                    break;

                case HUMAN:
                    if(ft){
                        if(r.blob.inPosition()){
                            r.collect();
                            r.blob.setTargetPosition(humanPose);
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.inPosition()){
                            r.stopCollect();
                            r.blob.setTargetPosition(shoot3Pose);
                            ft = true;
                            cs = STATES.SHOOT_HUMAN;
                        }
                    }
                    break;

                case SHOOT_HUMAN:
                    if(ft){
                        if(r.blob.inPosition()){
                            r.shoot();
                            ft = false;
                        }
                    }
                    else{
                        if(!r.shooting){
                            r.blob.setTargetPosition(parkPose);
                            cs = STATES.PARK;
                        }
                    }
                    break;

                case PARK:
                    if(r.blob.inPosition()){
                        cs = STATES.IDLE;
                    }
                    break;

                case IDLE:
                    break;
                
            }

            r.autoUpdate();
            csaver.endPoseAuto = new Pose(r.blob.odo.getX(), r.blob.odo.getY(), r.blob.odo.getHeading());

            telemetry.addData("cs", cs);
            telemetry.addData("Robot X", r.blob.odo.getX());
            telemetry.addData("Robot Y", r.blob.odo.getY());
            telemetry.addData("Robot H", Math.toRadians(r.blob.odo.getHeading()));
            telemetry.addData("Collect SM State", r.collectState);
            telemetry.addData("Shoot SM State", r.shootState);

            telemetry.update();

        }

    }


    void buildPoses(){

        gardenCollectPose = new Pose(gardenX, gardenY, Blob.toBlobHeading(Math.toRadians(gardenH)));
        shoot1Pose = new Pose(shoot1X, shoot1Y, Blob.toBlobHeading(Math.toRadians(shoot1H)));
        farFlowerPose = new Pose(farFlowerX, farFlowerY, Blob.toBlobHeading(Math.toRadians(farFlowerH)));
        humanPose = new Pose(humanX, humanY, Blob.toBlobHeading(Math.toRadians(humanH)));
        shoot2Pose = new Pose(shoot2X, shoot2Y, Blob.toBlobHeading(Math.toRadians(shoot2H)));
        closeFlowerPose = new Pose(closeFlowerX, closeFlowerY, Blob.toBlobHeading(Math.toRadians(closeFlowerH)));
        shoot3Pose = new Pose(shoot3X, shoot3Y, Blob.toBlobHeading(Math.toRadians(shoot3H)));
        parkPose = new Pose(parkX, parkY, Blob.toBlobHeading(Math.toRadians(parkH)));
        cpFlowerClosePose = new Pose(cpCloseFlowerX, cpCloseFlowerY, Blob.toBlobHeading(Math.toRadians(cpCloseFlowerH)));
        cpHumanPose = new Pose(cpHumanX, cpHumanY, Blob.toBlobHeading(Math.toRadians(cpHumanH)));

    }

}
