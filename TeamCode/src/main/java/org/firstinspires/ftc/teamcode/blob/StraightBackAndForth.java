package org.firstinspires.ftc.teamcode.blob;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.blob.Blob;
import com.blob.BlobParams;
import com.blob.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Config
@TeleOp
public class StraightBackAndForth extends LinearOpMode{

    Blob blob;
    BlobParams params = BlobConfig.params();

    public static double distance = 40;

    enum STATES{
        FORWARD,
        BACKWARD,
        IDLE
    }
    STATES cs = STATES.IDLE;

    boolean ft = true;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        blob = new Blob(hardwareMap, params, Blob.State.PID);

        waitForStart();

        cs = STATES.FORWARD;

        while (opModeIsActive()) {
            
            blob.update();

            switch (cs) {
                case FORWARD:
                    if(ft){
                        blob.setTargetPosition(new Pose(distance, 0, 0));
                        ft = false;
                    }
                    else if(blob.inPosition()){
                        cs = STATES.BACKWARD;
                        ft = true;
                    }   
                    break;

                case BACKWARD:
                    if(ft){
                        blob.setTargetPosition(new Pose(0, 0, 0));
                        ft = false;
                    }
                    else if(blob.inPosition()){
                        cs = STATES.FORWARD;
                        ft = true;
                    }   
                    break;                 
                    
                case IDLE:
                    break;

            }

            telemetry.addData("x", blob.odo.getX());
            telemetry.addData("y", blob.odo.getY());
            telemetry.addData("h", blob.odo.getHeading());
            telemetry.update();
        }


    }

}
