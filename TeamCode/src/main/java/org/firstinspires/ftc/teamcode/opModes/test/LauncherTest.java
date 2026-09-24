package org.firstinspires.ftc.teamcode.opModes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.robot.subsystems.Launcher;

@Config
@TeleOp
public class LauncherTest extends LinearOpMode {
    Launcher launcher;
    VoltageSensor vs;
    public static double targetVelocity = 0;
    public static boolean updateIdle = false;
    public static double bangBangVelocity = 0;

    @Override
    public void runOpMode() throws InterruptedException {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        launcher = new Launcher(hardwareMap);
        vs = hardwareMap.voltageSensor.iterator().next();

        waitForStart();

        while (opModeIsActive()){

            launcher.setTargetVelocity(targetVelocity);

            if(updateIdle){
                launcher.updateBangBang(bangBangVelocity);
            }
            else {
                launcher.updateTuning(vs.getVoltage());
            }


            telemetry.addData("current vel", launcher.currentVelocity);
            telemetry.addData("target vel", targetVelocity);
            telemetry.update();
        }
    }
}
