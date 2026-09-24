package org.firstinspires.ftc.teamcode.robot.robot_systems;

import com.acmerobotics.dashboard.config.Config;
import com.blob.Blob;
import com.blob.BlobParams;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.blob.BlobConfig;
import org.firstinspires.ftc.teamcode.config.Coordinates;
import org.firstinspires.ftc.teamcode.robot.subsystems.Hood;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.ShotSolver;

@Config
public class RobotSystems {

    public Launcher launcher;
    public Turret turret;
    public Hood hood;
    public Intake intake;
    public ShotSolver shotSolver;
    BlobParams blobParams = BlobConfig.params();
    public Blob blob;
    VoltageSensor vs;
    double robotVoltage;

    double goalX, goalY;

    public RobotSystems(HardwareMap hardwareMap){
        vs = hardwareMap.voltageSensor.iterator().next();
        launcher = new Launcher(hardwareMap);
        turret = new Turret(hardwareMap);
        hood = new Hood(hardwareMap);
        intake = new Intake(hardwareMap);
        shotSolver = new ShotSolver();
        blob = new Blob(hardwareMap, blobParams, Blob.State.DRIVE);
    }

    public void drive(Gamepad gamepad1) {
        double h  = blob.odo.getHeading();
        double Fx = -gamepad1.left_stick_y;
        double Fy = -gamepad1.left_stick_x;
        double forward =  Fx * Math.cos(h) + Fy * Math.sin(h);
        double left    = -Fx * Math.sin(h) + Fy * Math.cos(h);
        double strafe  = -left;
        double turn    =  gamepad1.right_stick_x;
        blob.setTargetVector(strafe, forward, turn);
        blob.update();
        shotSolver.setCommandStick(strafe, forward, turn, blob.maxPower);
    }

    double[] getGoalPos(){
        double x = blob.odo.getX();

        return x > Coordinates.SWITCH_GOAL_X ?
                new double[]{Coordinates.GOAL_B_X, Coordinates.GOAL_B_Y}
                : new double[]{Coordinates.GOAL_A_X, Coordinates.GOAL_A_Y};

    }

    short i = 1;
    public void update(double now){

        if(i == 10){
            robotVoltage = vs.getVoltage();
            i = 1;
        } else {
            i++;
        }

        shotSolver.updateFromBlob(blob, now);
        launcher.setTargetVelocity(shotSolver.targetVelocity);
        turret.setPosition(shotSolver.turretServoPos);
        hood.setPosition(shotSolver.hoodServoPos);

    }



}
