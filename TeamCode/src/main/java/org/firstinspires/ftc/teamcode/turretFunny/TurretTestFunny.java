package org.firstinspires.ftc.teamcode.turretFunny;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.blob.Blob;
import com.blob.BlobParams;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.blob.BlobConfig;
import org.firstinspires.ftc.teamcode.config.Coordinates;
import org.firstinspires.ftc.teamcode.robot.subsystems.ServoTurret;

@Config
@TeleOp
public class TurretTestFunny extends LinearOpMode {

    public enum Mode { TRACK, FIXED_ROBOT_ANGLE, PID_OFF }

    public static Mode mode = Mode.FIXED_ROBOT_ANGLE;
    public static double angle = 90; // grade, unghi fata de robot, pentru FIXED_ROBOT_ANGLE

    // Tinta: CELL-ul orientat in sus se alege dupa starea HIVE-ului, nu dupa Y-ul robotului.
    public static boolean useGoalA = true;
    public static boolean legacyYSwitch = false; // doar pentru comparatie cu codul vechi

    // De masurat. Valorile initiale reproduc comportamentul vechi.
    public static double TURRET_OFFSET_X = -0.751, TURRET_OFFSET_Y = 0;
    public static double MUZZLE_LATERAL = 0;
    public static double TICKS_PER_REV = 24576;
    public static double ENCODER_SIGN = 1;
    public static double ZERO_ANGLE_DEG = 180;
    public static double MIN_MECH_DEG = -180, MAX_MECH_DEG = 180;
    public static double LEAD_TIME = 0;

    ServoTurret turret;
    VoltageSensor vs;
    BlobParams blobParams = BlobConfig.params();
    Blob blob;
    final TurretAimer aimer = new TurretAimer();
    final TurretAimer.Params params = new TurretAimer.Params();

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(
                telemetry, FtcDashboard.getInstance().getTelemetry()
        );

        turret = new ServoTurret(hardwareMap);
        blob = new Blob(hardwareMap, blobParams, Blob.State.DRIVE);
        turret.tuning = true;
        vs = hardwareMap.voltageSensor.iterator().next();

        while (opModeInInit()){
            blob.odo.setPose(Coordinates.zeroPose);
            blob.odo.update();
        }

        waitForStart();

        ElapsedTime loopTimer = new ElapsedTime();
        boolean lastA = false;

        while (opModeIsActive()) {
            // Mai intai poza, ca tinta sa nu fie calculata din bucla trecuta.
            blob.update();

            if (gamepad1.a && !lastA) useGoalA = !useGoalA;
            lastA = gamepad1.a;

//            syncParams();

            double x = blob.odo.getX(), y = blob.odo.getY(), h = blob.odo.getHeading();
            double vx = blob.odo.getVelX(), vy = blob.odo.getVelY();
            double omega = blob.odo.getAngularVelocity();
            double[] goal = getGoalPos(y);

            aimer.compute(x, y, h, vx, vy, omega, goal[0], goal[1], turret.currentPosition, params);


            turret.setPidOn(mode != Mode.PID_OFF);
            if (mode == Mode.TRACK) {
                turret.setTargetPosition(aimer.targetTicks);
                turret.setTargetVelocity(aimer.targetTicksPerSec);
            } else {
                double ticks = aimer.ticksForRobotAngle(
                        Math.toRadians(angle), turret.currentPosition, params);
                turret.setTargetPosition(ticks);
                turret.setTargetVelocity(0);
            }

            turret.update(vs.getVoltage());

            // Control: PID vs encoder. Geometrie: encoder vs tinta.
            double controlErrorTicks = turret.targetPosition - turret.currentPosition;
            double measuredPhi = TurretAimer.measuredRobotAngle(turret.currentPosition, params);
            double aimError = TurretAimer.wrap(aimer.firingAngle - (h + measuredPhi));

            telemetry.addData("mode", mode);
            telemetry.addData("goal", "%s  X %.2f  Y %.2f", useGoalA ? "A" : "B", goal[0], goal[1]);
            telemetry.addData("reachable", aimer.reachable);
            telemetry.addData("robot x", x);
            telemetry.addData("robot y", y);
            telemetry.addData("robot h", Math.toDegrees(h));
            telemetry.addData("pivot x", aimer.pivotX);
            telemetry.addData("pivot y", aimer.pivotY);
            telemetry.addData("distance", aimer.distance);
            telemetry.addData("current ticks", turret.currentPosition);
            telemetry.addData("target ticks", turret.targetPosition);
            telemetry.addData("control error ticks", controlErrorTicks);
            telemetry.addData("target phi deg", Math.toDegrees(aimer.robotAngle));
            telemetry.addData("measured phi deg", Math.toDegrees(measuredPhi));
            telemetry.addData("aim error deg", Math.toDegrees(aimError));
            telemetry.addData("miss at goal in", aimer.distance * Math.sin(aimError));
            telemetry.addData("power", turret.pidPower);
            telemetry.addData("loop ms", loopTimer.milliseconds());
            telemetry.addData("Target", turret.targetPosition);
            telemetry.addData("Profile Position", turret.profilePosition);
            telemetry.addData("Current Position", turret.currentPosition);
            telemetry.addData("Profile Velocity", turret.profileVelocity);
            telemetry.addData("PID Power", turret.pidPower);
            loopTimer.reset();
            telemetry.update();
        }
    }

    void syncParams() {
        params.offsetX = TURRET_OFFSET_X;
        params.offsetY = TURRET_OFFSET_Y;
        params.muzzleLateral = MUZZLE_LATERAL;
        params.ticksPerRev = TICKS_PER_REV;
        params.encoderSign = ENCODER_SIGN;
        params.zeroAngle = Math.toRadians(ZERO_ANGLE_DEG);
        params.minMech = Math.toRadians(MIN_MECH_DEG);
        params.maxMech = Math.toRadians(MAX_MECH_DEG);
        params.leadTime = LEAD_TIME;
    }

    double[] getGoalPos(double robotY) {
        boolean a = legacyYSwitch ? robotY <= Coordinates.SWITCH_GOAL_Y : useGoalA;
        return a
                ? new double[]{Coordinates.GOAL_A_X, Coordinates.GOAL_A_Y}
                : new double[]{Coordinates.GOAL_B_X, Coordinates.GOAL_B_Y};
    }
}