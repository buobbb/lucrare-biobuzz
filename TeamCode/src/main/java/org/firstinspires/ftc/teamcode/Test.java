package org.firstinspires.ftc.teamcode;

import com.blob.Blob;
import com.blob.BlobParams;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.blob.BlobConfig;

public class Test extends LinearOpMode {

    BlobParams params = BlobConfig.params();
    Blob blob;

    @Override
    public void runOpMode() throws InterruptedException {
        blob = new Blob(hardwareMap, params, Blob.State.PID);
    }
}
