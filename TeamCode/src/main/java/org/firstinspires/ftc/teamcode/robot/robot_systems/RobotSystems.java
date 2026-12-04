package org.firstinspires.ftc.teamcode.robot.robot_systems;

import com.acmerobotics.dashboard.config.Config;
import com.blob.Blob;
import com.blob.BlobParams;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.subsystems.ServoTurret;
import org.firstinspires.ftc.teamcode.robot.subsystems.TurretPula;
import org.firstinspires.ftc.teamcode.shootOnMove.ShootOnMove;
import org.firstinspires.ftc.teamcode.blob.BlobConfig;
import org.firstinspires.ftc.teamcode.config.Coordinates;
import org.firstinspires.ftc.teamcode.robot.subsystems.Hood;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Laser;
import org.firstinspires.ftc.teamcode.robot.subsystems.LauncherBun;
import org.firstinspires.ftc.teamcode.robot.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.robot.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.turretFunny.TurretAimer;
import org.firstinspires.ftc.teamcode.turretFunny.TurretFunny;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

@Config
public class RobotSystems {

    public LauncherBun launcher;
    public Ramp ramp;
    public ShootOnMove som;
    public Laser l1, l2, l3, l4;
    public Hood hood;
    public Intake intake;
    public Stopper stopper;
    BlobParams blobParams = BlobConfig.params();
    public Blob blob;
    VoltageSensor vs;
    ElapsedTime laserTimer, dtTimer, shootTimer;
    double robotVoltage;
    TurretPula turretPula;

    public boolean somEnabled = false;
    public static double somChassisSpeed = 0.5;
    double chassisSpeedReducer = 1;

    public RobotSystems(HardwareMap hardwareMap){
        l1 = new Laser(hardwareMap, 1);
        l2 = new Laser(hardwareMap, 2);
        l3 = new Laser(hardwareMap, 3);
        l4 = new Laser(hardwareMap, 4);
        som = new ShootOnMove();
        turretPula = new TurretPula(hardwareMap);
        laserTimer = new ElapsedTime();
        dtTimer = new ElapsedTime();
        shootTimer = new ElapsedTime();
        vs = hardwareMap.voltageSensor.iterator().next();
        ramp = new Ramp(hardwareMap);
        launcher = new LauncherBun(hardwareMap);
        hood = new Hood(hardwareMap);
        intake = new Intake(hardwareMap);
        stopper = new Stopper(hardwareMap);
        blob = new Blob(hardwareMap, blobParams, Blob.State.DRIVE);
        hoodPos = hoodPosStatic;
    }

    public void init(){
        ramp.init();
        stopper.init();
        setHoodPos();
    }

    public static double rotSpeed = 1;
    public void drive(Gamepad gamepad1) {
        double h  = blob.odo.getHeading();
        double Fx = gamepad1.left_stick_y;
        double Fy = gamepad1.left_stick_x;
        double forward =  Fx * Math.cos(h) + Fy * Math.sin(h);
        double left    = -Fx * Math.sin(h) + Fy * Math.cos(h);
        double strafe  = -left;
        double turn    =  -gamepad1.right_stick_x;
        blob.setTargetVector(strafe * chassisSpeedReducer, forward * chassisSpeedReducer, turn * rotSpeed);
    }

    public static double laserTime = 300;
    public void collect(){
        if(collectState != 0) {
            collectState = 0;
            intake.stop();
            return;
        }
        collectState = 1;
        intake.collect();
    }

    public void stopCollect(){
        collectState = 0;
        intake.stop();
    }

    int collectState = 0;
    boolean ft = true;

    public boolean rumble = false;
    void updateCollectSM(){

        switch (collectState){

            case 0:
                break;

            case 1:
                if(l4.isTrue()) {
                    collectState++;
                    laserTimer.reset();
                }
                break;

            case 2:
                if(ft){
                    if(laserTimer.milliseconds() > laserTime){
                        ft = false;
                    }
                }
                else{
                    if(l3.isTrue()) {
                        collectState++;

                        ft = true;
                        laserTimer.reset();
                    }
                }
                break;

            case 3:
                if(ft){
                    if(laserTimer.milliseconds() > laserTime){
                        ft = false;
                    }
                }
                else{
                    if(l2.isTrue()) {
                        collectState++;
                        ft = true;
                        laserTimer.reset();
                    }
                }
                break;

            case 4:
                if(laserTimer.milliseconds() > 250){
                    intake.stopTransfer();
                    collectState++;
                    ft = true;
                    laserTimer.reset();
                }
                break;

            case 5:
                if(ft){
                    if(laserTimer.milliseconds() > laserTime){
                        ft = false;
                    }
                }
                else{
                    if(l1.isTrue()) {
                        stopCollect();
                        rumble = true;
                        ft = true;
                    }
                }
                break;
        }

    }

    public void shoot(){
        shootState = 1;
        stopCollect();
        stopper.open();
        shootTimer.reset();
        if(somEnabled) chassisSpeedReducer = somChassisSpeed;
    }

    int shootState = 0;
    public static double timeToShoot = 900;
    void updateShootSM(){

        switch (shootState){

            case 0:
                break;


            case 1:
                if(shootTimer.milliseconds() > 200){
                    if(!hoodZenk) hoodZenk = true;
                    intake.feedShooter();
                    shootState++;
                    shootTimer.reset();
                }
                break;

            case 2:
                if(shootTimer.milliseconds() > timeToShoot){
                    intake.stop();
                    stopper.close();
                    shootState = 0;
                    if(somEnabled) chassisSpeedReducer = 1;
                    if(hoodZenk) hoodZenk = false;
                    setHoodPos();
                }
                break;

        }

    }


    double[] getGoalPos(double robotY) {
        boolean a = robotY <= Coordinates.SWITCH_GOAL_Y;
        return a
                ? new double[]{Coordinates.GOAL_A_X, Coordinates.GOAL_A_Y}
                : new double[]{Coordinates.GOAL_B_X, Coordinates.GOAL_B_Y};
    }

    short i = 10;

    public double teleopOffset = 0;

    public static double LAUNCHER_FUNNY = 0.985;
    public static double LAUNCHER_FUNNY_B = 0.985;
    public double teleopLauncherFunny = 0;
    public static double hoodPosStatic = 0.38;
    public double hoodPos;
    public static double hoodFunny = 0.0022;
    public double distance;
    public boolean hoodZenk = false;

    public void simpleUpdate(){

        blob.update();

        if(i == 10){
            robotVoltage = vs.getVoltage();
            i = 1;
        } else {
            i++;
        }

        double x = blob.odo.getX(), y = blob.odo.getY(), h = blob.odo.getHeading();
        double[] goal = getGoalPos(y);

        trackTurret(x, y, h, goal[0], goal[1]);

        double disX = goal[0] - x;
        double disY = goal[1] - y;

        distance = Math.hypot(disX, disY);

        double launcherFunny = y > Coordinates.SWITCH_GOAL_Y ? LAUNCHER_FUNNY_B : LAUNCHER_FUNNY;
        launcher.setTargetVelocity(
                (0.0863709 * distance * distance - 6.12217 * distance + 1744.73255) * (launcherFunny + teleopLauncherFunny)
        );

        if(hoodZenk){

            hoodPos += hoodFunny;

            hood.setPosition(
                MathUtils.clamp(hoodPos, 0, hoodPosStatic + 0.25)
            );

        }
        else hoodPos = hoodPosStatic;

        launcher.update(robotVoltage);
    }

    public static double turretOffset = 8.5;

    public void trackTurret(double robotX, double robotY, double robotH, double goalX, double goalY){
        double turretX = robotX - 0.751 * Math.cos(robotH) + 0 * Math.sin(robotH);
        double turretY = robotY - 0.751 * Math.sin(robotH) + 0 * Math.cos(robotH);

        double dx = goalX - turretX;
        double dy = goalY - turretY;

        double targetAngle = Math.atan2(dy, dx);
        targetAngle = MathUtils.wrapAngle(targetAngle - robotH + Math.PI);
        targetAngle = Math.toDegrees(targetAngle + Math.toRadians(turretOffset + teleopOffset));
        targetAngle = MathUtils.clamp(targetAngle, -180, 180);
        targetAngle = 0.5 + MathUtils.degreesToServoOffset(targetAngle);
        targetAngle = MathUtils.clamp(targetAngle, 0, 1);

        turretPula.goToPos(targetAngle);
    }

    public void setHoodPos(){
        hood.setPosition(hoodPosStatic);
    }


    double lastX, lastY;
    boolean somFirstUpdate = true;

    public double somRawVx, somRawVy;
    public double somDt;



    public void somUpdate() {

        blob.update();

        if (somFirstUpdate) {
            dtTimer.reset();
        }

        if (i == 10) {
            robotVoltage = vs.getVoltage();
            i = 1;
        } else {
            i++;
        }

        double x = blob.odo.getX();
        double y = blob.odo.getY();
        double h = blob.odo.getHeading();

        double[] goal = getGoalPos(y);

        somDt = dtTimer.seconds();
        dtTimer.reset();

        if (somFirstUpdate) {
            lastX = x;
            lastY = y;
            somFirstUpdate = false;
            somDt = 0;
        }

        if (somDt > 1e-4) {
            somRawVx = (x - lastX) / somDt;
            somRawVy = (y - lastY) / somDt;
        } else {
            somRawVx = 0;
            somRawVy = 0;
        }

        lastX = x;
        lastY = y;

        som.update(
                somDt,
                somRawVx,
                somRawVy,
                x,
                y,
                goal[0],
                goal[1]
        );

        trackTurret(
                x,
                y,
                h,
                som.aimX,
                som.aimY
        );

        distance = som.aimDist;

        double launcherFunny =
                y > Coordinates.SWITCH_GOAL_Y
                        ? LAUNCHER_FUNNY_B
                        : LAUNCHER_FUNNY;

        launcher.setTargetVelocity(
                (0.0863709 * distance * distance
                        - 6.12217 * distance
                        + 1744.73255)
                        * (launcherFunny + teleopLauncherFunny)
        );

        if (hoodZenk) {
            hoodPos += hoodFunny;

            hood.setPosition(
                    MathUtils.clamp(
                            hoodPos,
                            0,
                            hoodPosStatic + 0.25
                    )
            );
        } else {
            hoodPos = hoodPosStatic;
        }

        launcher.update(robotVoltage);
    }


    public void update() {

        if (somEnabled) {
            somUpdate();
        } else {
            simpleUpdate();
            somFirstUpdate = true;
            som.reset();
            somRawVx = 0;
            somRawVy = 0;
        }

        updateCollectSM();
        updateShootSM();
    }




}
