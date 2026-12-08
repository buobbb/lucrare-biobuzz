package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.blob.Blob;
import com.blob.BlobParams;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.blob.BlobConfig;
import org.firstinspires.ftc.teamcode.config.Coordinates;
import org.firstinspires.ftc.teamcode.robot.subsystems.Hood;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.robot.subsystems.LauncherBun;
import org.firstinspires.ftc.teamcode.robot.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.robot.subsystems.TurretPula;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.utils.StickyGamepad;

@Config
@TeleOp
public class RegressionTuner extends LinearOpMode {

    TurretPula turret;
    Launcher launcher;
    Hood hood;
    Stopper stopper;
    Intake intake;
    VoltageSensor vs;
    BlobParams blobParams = BlobConfig.params();
    Blob blob;
    double teleopOffset = 0;
    ElapsedTime intakeFunnyTimer;
    public boolean intakeZenk = false;
    public static double intakeFunny = 0.015;
    public static double intakeZenkInterval = 13; //ms
    public double intakePower = 1;
    public static double launcherVel = 0, hoodPosStatic = 0.395;
    StickyGamepad g;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        intake = new Intake(hardwareMap);
        stopper = new Stopper(hardwareMap);
        hood = new Hood(hardwareMap);
        g = new StickyGamepad(gamepad1, this);
        turret = new TurretPula(hardwareMap);
        launcher = new Launcher(hardwareMap);
        blob = new Blob(hardwareMap, blobParams, Blob.State.DRIVE);
        intakeFunnyTimer = new ElapsedTime();
        vs = hardwareMap.voltageSensor.iterator().next();

        while (opModeInInit()){
            blob.odo.setPose(Coordinates.zeroPose);
            blob.odo.update();
        }

        waitForStart();

        while (opModeIsActive()){


            blob.update();
            g.update();

            drive(gamepad1);

            if (g.right_bumper) {
    intakeZenk = !intakeZenk;

    if (intakeZenk) {
        intakePower = 1;
        intakeFunnyTimer.reset();
    } else {
        intake.stop();
        intakePower = 1;
    }
}

            if(g.x){
                if(stopper.cs != Stopper.STATES.CLOSED) stopper.close();
                else stopper.open();
            }

            hood.setPosition(hoodPosStatic);


            double x = blob.odo.getX(), y = blob.odo.getY(), h = blob.odo.getHeading();
            double[] goal = getGoalPos(y);

            trackTurret(x, y, h, goal[0], goal[1]);

            if(g.dpad_right) teleopOffset -= 2;
            if(g.dpad_left) teleopOffset += 2;


            if(g.left_bumper) launcher.setTargetVelocity(launcherVel);
            if(g.b) launcher.stop();



            if (intakeZenk) {
    if (intakeFunnyTimer.milliseconds() > intakeZenkInterval) {
        intakePower = MathUtils.clamp(
            intakePower - intakeFunny, 0, 1
        );

        intakeFunnyTimer.reset();
    }

    intake.setPower(intakePower);
}

            launcher.update(vs.getVoltage());

            double disX = goal[0] - x;
            double disY = goal[1] - y;

            double distanceToGoal = Math.hypot(disX, disY);

            telemetry.addData("x", x);
            telemetry.addData("y", y);
            telemetry.addData("h", h);
            telemetry.addData("distance to goal", distanceToGoal);
            telemetry.addData("launcher current vel", launcher.getCurrentVel());
            telemetry.addData("launcher target vel", launcher.targetVelocity);
            telemetry.addData("voltage", vs.getVoltage());
            telemetry.update();


        }
    }

    double[] getGoalPos(double robotY) {
        boolean a = robotY <= Coordinates.SWITCH_GOAL_Y;
        return a
                ? new double[]{Coordinates.GOAL_A_X, Coordinates.GOAL_A_Y}
                : new double[]{Coordinates.GOAL_B_X, Coordinates.GOAL_B_Y};
    }



    public void drive(Gamepad gamepad1) {
        double h = blob.odo.getHeading();
        double Fx = gamepad1.left_stick_y;
        double Fy = gamepad1.left_stick_x;
        double forward = Fx * Math.cos(h) + Fy * Math.sin(h);
        double left = -Fx * Math.sin(h) + Fy * Math.cos(h);
        double strafe = -left;
        double turn = -gamepad1.right_stick_x;
        blob.setTargetVector(strafe, forward, turn);
    }

    public void trackTurret(double robotX, double robotY, double robotH, double goalX, double goalY){
        double turretX = robotX - 0.751 * Math.cos(robotH) + 0 * Math.sin(robotH);
        double turretY = robotY - 0.751 * Math.sin(robotH) + 0 * Math.cos(robotH);

        double dx = goalX - turretX;
        double dy = goalY - turretY;

        double targetAngle = Math.atan2(dy, dx);
        targetAngle = MathUtils.wrapAngle(targetAngle - robotH + Math.PI);
        targetAngle = Math.toDegrees(targetAngle + Math.toRadians(8.5 + teleopOffset));
        targetAngle = MathUtils.clamp(targetAngle, -180, 180);
        targetAngle = 0.5 + MathUtils.degreesToServoOffset(targetAngle);
        targetAngle = MathUtils.clamp(targetAngle, 0, 1);

        turret.goToPos(targetAngle);
    }
}
