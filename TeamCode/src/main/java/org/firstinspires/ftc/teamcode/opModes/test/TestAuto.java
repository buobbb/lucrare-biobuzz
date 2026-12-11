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
public class TestAuto extends LinearOpMode{

    RobotSystems r;
    CoordinateSaver csaver = CoordinateSaver.getInstance();

    ElapsedTime timer, autoTimer;
    public static double autoTime = 30;

    boolean ft = true;
    enum STATES{
        IDLE,
        PRE_PRELOAD,
        PRELOAD,
        CP_SHOOT_GARDEN, SHOOT_GARDEN,
        FAR_FLOWER, FAR_FLOWER_SHOOT,
        TURN_HUMAN, CP_HUMAN, HUMAN, SHOOT_HUMAN,
        CP_CLOSE_FLOWER, CLOSE_FLOWER, SHOOT_CLOSE_FLOWER,
        PARK
    }
    STATES cs = STATES.PRE_PRELOAD;

    public static double turretAngle1 = -60;
    public static double turretAngle2 = -150;
    public static double turretAngle3 = 7;
    public static double turretAngle4 = 15;
    public static double turretAngle5 = 15;

    public static double fsCollect1Time = 5000;
    public static double fsCollect2Time = 5000;
    public static double fsCollect3Time = 5000;
    public static double fsCollect4Time = 5000;

    boolean enterFs = false;

    Pose gardenCollectPose, shoot1Pose,
    farFlowerPose, humanPose, shoot2Pose,
    closeFlowerPose, shoot3Pose, parkPose,
    cp1FlowerClosePose, cp1HumanPose, cpShoot1Pose, 
    cpFarFlowerPose, cp2FlowerClosePose, cpShoot3Pose,
    cp2HumanPose, shootHumanPose, cpShootHumanPose;

    public static double hood1 = 0.37;
    public static double hood2 = 0.2;
    public static double hood3 = 0.2;
    public static double hood4 = 0.3;
    public static double hood5 = 0.3;
    
    public static double gardenX = 6, gardenY = 11, gardenH = -90;
    public static double shoot1X = 30.9, shoot1Y = 128.7, shoot1H = -90;
    public static double cpShoot1X = 29.8, cpShoot1Y = 16.9, cpShoot1H = -90;
    public static double farFlowerX = 48.5, farFlowerY = 126.75, farFlowerH = 90;
    public static double cpFarFlowerX = 48.5, cpFarFlowerY = 121.3, cpFarFlowerH = 90;
    public static double closeFlowerX = 17.7, closeFlowerY = 46.8, closeFlowerH = 180;
    public static double cp1CloseFlowerX = 32.6, cp1CloseFlowerY = 117.6, cpCloseFlowerH = 90;
    public static double cp2CloseFlowerX = 20.1, cp2CloseFlowerY = 46.8;
    public static double shoot2X = 30, shoot2Y = 10, shoot2H = 90;
    public static double humanX = 7.35, humanY = 88.8, humanH = 90;
    public static double cp1HumanX = 26, cp1HumanY = 56.2, cp1HumanH = 118.5;
    public static double cp2HumanX = 7.35, cp2HumanY = 67.3, cp2HumanH = 90;
    public static double shootHumanX = 37.9, shootHumanY = 9.75, shootHumanH = 108.5;
    public static double cpShootHumanX = 14.1, cpShootHumanY = 78.75, cpShootHumanH = 108.5;
    public static double shoot3X = 51.2, shoot3Y = 9.8, shoot3H = 132.5;
    public static double cpShoot3X = 21.15, cpShoot3Y = 42.3, cpShoot3H = 132.5;
    public static double parkX = 14, parkY = 85, parkH = 132.5;

    public static double shoot1HeadingThreshold = 0.1;
    public static double extendRampThreshold = 0.5;

    public static double gardenCollectSpeed = 0.5;
    public static double flowerCollectSpeed = 1;
    public static double humanCollectSpeed = 1;
    public static double maxSpeed = 1;

    public static double timeToReadyLauncher = 1000;

    public static double progressCpShoot1 = 0.85;
    public static double progressCp1CloseFlower = 0.85;
    public static double progressCp2CloseFlower = 0.85;
    public static double progressCpShoot3 = 0.85;
    public static double progressCp1Human = 0.85;
    public static double progressCp2Human = 0.92;
    public static double progressShootHuman = 0.85;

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

        r.blob.setTargetPosition(Coordinates.startAPose);
        r.blob.update();

        timer.reset();
    
        r.setHoodPos(hood1);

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
                            timer.reset();
                        }
                    }
                    else{
                        if(!r.collecting || r.blob.inPosition() || timer.milliseconds() > fsCollect1Time){
                            cs = STATES.CP_SHOOT_GARDEN;
                            r.blob.maxPower = maxSpeed;
                            r.blob.setTargetPosition(cpShoot1Pose);
                            r.setTurretAngle(turretAngle2);
                            r.setHoodPos(hood2);
                            ft = true;
                        }
                    }
                    break;

                case CP_SHOOT_GARDEN:
                    if(ft){
                        if(r.blob.progress > progressCpShoot1){
                            ft = false;
                            r.blob.setTargetPosition(shoot1Pose);
                        }
                    }
                    else{
                        if(r.blob.inPosition()){
                            r.shoot();
                            cs = STATES.SHOOT_GARDEN;
                            ft = true;
                        }
                    }
                    break;    

                case SHOOT_GARDEN:
                    if(ft){
                        if(!r.shooting){
                            r.blob.setTargetPosition(cpFarFlowerPose);
                            r.setTurretAngle(turretAngle3);
                            r.setHoodPos(hood3);
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.inPosition()){
                            r.blob.setTargetPosition(farFlowerPose);
                            ft = true;
                            cs = STATES.FAR_FLOWER;
                        }
                    }
                    break;

                case FAR_FLOWER:
                    if(ft){
                        if(r.blob.inPosition()){
                            r.ramp.extend();
                            r.collect();
                            ft = false;
                            timer.reset();
                        }
                    }
                    else{
                        if(!r.collecting || timer.milliseconds() > fsCollect2Time){
                            r.ramp.close();
                            ft = true;
                            cs = STATES.FAR_FLOWER_SHOOT;
                            r.shoot();
                        }
                    }
                    break;

                case FAR_FLOWER_SHOOT:
                    if(ft){
                        if(!r.shooting){
                            r.blob.setTargetPosition(cp1FlowerClosePose);
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.progress > progressCp1CloseFlower){
                            r.setTurretAngle(turretAngle4);
                            r.setHoodPos(hood4);
                            r.blob.setTargetPosition(cp2FlowerClosePose);
                            ft = true;
                            cs = STATES.CP_CLOSE_FLOWER;
                        }
                    }
                    break;

                case CP_CLOSE_FLOWER:
                    if(ft){
                        if(r.blob.progress > progressCp2CloseFlower){
                            r.blob.turnToRadians(Blob.toBlobHeading(Math.toRadians(closeFlowerH)));
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.inPosition()){
                            ft = true;
                            cs = STATES.CLOSE_FLOWER;
                            r.blob.setTargetPosition(closeFlowerPose);
                        }
                    }
                    break;                    

                case CLOSE_FLOWER:
                    if(ft){
                        if(r.blob.inPosition()){
                            r.ramp.extend();
                            ft = false;
                            r.collect();
                            timer.reset();
                        }
                    }
                    else{
                        if(!r.collecting || timer.milliseconds() > fsCollect3Time){
                            r.ramp.close();
                            r.blob.setTargetPosition(cpShoot3Pose);
                            ft = true;
                            cs = STATES.SHOOT_CLOSE_FLOWER;
                        }
                    }
                    break;

                case SHOOT_CLOSE_FLOWER:
                    if(ft){
                        if(r.blob.progress > progressCpShoot3){
                            r.blob.setTargetPosition(shoot3Pose);
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.inPosition()){
                            r.shoot();
                            ft = true;
                            cs = STATES.TURN_HUMAN;
                        }
                    }
                    break;

                case TURN_HUMAN:
                    if(!r.shooting){
                        r.blob.turnToRadians(Blob.toBlobHeading(Math.toRadians(cp1HumanH)));
                        cs = STATES.CP_HUMAN;
                    }
                    break;                    

                case CP_HUMAN:
                    if(ft){
                        if(r.blob.inPosition()){
                            r.blob.setTargetPosition(cp1HumanPose);
                            r.setTurretAngle(turretAngle5);
                            r.setHoodPos(hood5);
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.progress > progressCp1Human){
                            r.blob.setTargetPosition(cp2HumanPose);
                            ft = true;
                            cs = STATES.HUMAN;
                        }
                    }
                    break;

                case HUMAN:
                    if(ft){
                        if(r.blob.progress > progressCp2Human){
                            r.blob.setTargetPosition(humanPose);
                            r.collect();
                            ft = false;
                            timer.reset();
                        }
                    }
                    else{
                        if(!r.collecting || timer.milliseconds() > fsCollect4Time){
                            r.blob.setTargetPosition(cpShootHumanPose);
                            ft = true;
                            cs = STATES.SHOOT_HUMAN;
                        }
                    }
                    break;    

                case SHOOT_HUMAN:
                    if(ft){
                        if(r.blob.progress > progressShootHuman){
                            r.blob.setTargetPosition(shootHumanPose);
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.inPosition()){
                            r.shoot();
                            cs = STATES.PARK;
                            ft = true;
                        }
                    }
                    break;

                case PARK:
                    if(ft){
                        if(!r.shooting){
                            r.blob.setTargetPosition(parkPose);
                            ft = false;
                        }
                    }
                    else{
                        if(r.blob.inPosition()){
                            cs = STATES.IDLE;
                        }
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
        cpShoot1Pose = new Pose(cpShoot1X, cpShoot1Y, Blob.toBlobHeading(Math.toRadians(cpShoot1H)));
        farFlowerPose = new Pose(farFlowerX, farFlowerY, Blob.toBlobHeading(Math.toRadians(farFlowerH)));
        cpFarFlowerPose = new Pose(cpFarFlowerX, cpFarFlowerY, Blob.toBlobHeading(Math.toRadians(cpFarFlowerH)));
        humanPose = new Pose(humanX, humanY, Blob.toBlobHeading(Math.toRadians(humanH)));
        shoot2Pose = new Pose(shoot2X, shoot2Y, Blob.toBlobHeading(Math.toRadians(shoot2H)));
        closeFlowerPose = new Pose(closeFlowerX, closeFlowerY, Blob.toBlobHeading(Math.toRadians(closeFlowerH)));
        shoot3Pose = new Pose(shoot3X, shoot3Y, Blob.toBlobHeading(Math.toRadians(shoot3H)));
        cpShoot3Pose = new Pose(cpShoot3X, cpShoot3Y, Blob.toBlobHeading(Math.toRadians(cpShoot3H)));
        parkPose = new Pose(parkX, parkY, Blob.toBlobHeading(Math.toRadians(parkH)));
        cp1FlowerClosePose = new Pose(cp1CloseFlowerX, cp1CloseFlowerY, Blob.toBlobHeading(Math.toRadians(cpCloseFlowerH)));
        cp2FlowerClosePose = new Pose(cp2CloseFlowerX, cp2CloseFlowerY, Blob.toBlobHeading(Math.toRadians(cpCloseFlowerH)));
        cp1HumanPose = new Pose(cp1HumanX, cp1HumanY, Blob.toBlobHeading(Math.toRadians(cp1HumanH)));
        cp2HumanPose = new Pose(cp2HumanX, cp2HumanY, Blob.toBlobHeading(Math.toRadians(cp2HumanH)));
        shootHumanPose = new Pose(shootHumanX, shootHumanY, Blob.toBlobHeading(Math.toRadians(shootHumanH)));
        cpShootHumanPose = new Pose(cpShootHumanX, cpShootHumanY, Blob.toBlobHeading(Math.toRadians(cpShootHumanH)));

    }

}
