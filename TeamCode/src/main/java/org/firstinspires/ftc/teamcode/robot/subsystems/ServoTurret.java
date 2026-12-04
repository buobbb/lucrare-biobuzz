package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.teamcode.config.Hardware;
import org.firstinspires.ftc.teamcode.utils.LowPassFilter;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.utils.MotionProfile;
import org.firstinspires.ftc.teamcode.utils.PIDController;


@Config
public class ServoTurret {
    public CRServo s1, s2;
    public DcMotorEx encoder;
    LowPassFilter filter;
    public static double filterValue = 0.7;
    MotionProfile mp;
    public static double maxVelocity = 2500;
    public static double maxAcceleration = 5000;
    public double profilePosition, profileVelocity;
    public int targetPosition = 0, currentPosition = 0;
    public double targetVelocity = 0; // ticks/s
    public PIDController pidController, pidController2;
    public double pidPower = 0;
    boolean pidOn = true;
    public static boolean reverseServos = false;
    public static double kP = 0, kI = 0, kD = 0;
    public static double kP2 = 0, kI2 = 0, kD2 = 0;
    public static double ff1 = 0, ff2 = 0;
    public static double kS = 0, kSDeadband = 2;
    public static double kV = 0; // putere per tick/s; 0 = dezactivat
    public static double pidSwitchThreshold = 200;
    public static boolean useGainSwitch = true;
    public static double nominalVoltage = 12.0;
    public boolean tuning = false;

    public ServoTurret(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /** resetEncoder = false pastreaza pozitia din autonom in TeleOp. */
    public ServoTurret(HardwareMap hardwareMap, boolean resetEncoder) {
        filter = new LowPassFilter(filterValue, 0);
        s1 = hardwareMap.get(CRServo.class, Hardware.TURRET_SERVO1);
        s2 = hardwareMap.get(CRServo.class, Hardware.TURRET_SERVO2);
        encoder = hardwareMap.get(DcMotorEx.class, Hardware.TURRET_ENCODER);

        mp = new MotionProfile(maxVelocity, maxAcceleration);

        if (resetEncoder) encoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        s1.setDirection(reverseServos ? CRServo.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        s2.setDirection(reverseServos ? CRServo.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        pidController = new PIDController(kP, kI, kD, ff1, ff2);
        pidController2 = new PIDController(kP2, kI2, kD2);
    }

    public void setTargetPosition(double pos) {
        targetPosition = (int) Math.round(pos);
    }

    public void setTargetVelocity(double ticksPerSec) {
        targetVelocity = ticksPerSec;
    }

    public void togglePid() { pidOn = !pidOn; }
    public void setPidOn(boolean on) { pidOn = on; }

    public void update(double robotVoltage) {
        if (tuning) {
            pidController.kp = kP;
            pidController.ki = kI;
            pidController.kd = kD;
            pidController2.kp = kP2;
            pidController2.ki = kI2;
            pidController2.kd = kD2;
        }

        // Citit si cu PID oprit: calibrarea cu mana are nevoie de pozitie.
        currentPosition = encoder.getCurrentPosition();

        mp.setConstraints(maxVelocity, maxAcceleration);

        if (pidOn) {
            mp.update(targetPosition);
        } else {
            mp.reset(currentPosition);
        }

        profilePosition = mp.getPosition();
        profileVelocity = mp.getVelocity();

        if (pidOn) {
            double error = profilePosition - currentPosition;

            double far = pidController.calculate(profilePosition, currentPosition);
            double near = pidController2.calculate(profilePosition, currentPosition);
            pidPower = (useGainSwitch && Math.abs(error) <= pidSwitchThreshold) ? near : far;

            pidPower += kV * profileVelocity;
            if (Math.abs(error) > kSDeadband) pidPower += kS * Math.signum(error);

            pidPower *= nominalVoltage / robotVoltage;
            pidPower = MathUtils.clamp(pidPower, -1.0, 1.0);
            s1.setPower(pidPower);
            s2.setPower(pidPower);
        } else {
            s1.setPower(0);
            s2.setPower(0);
        }
    }
}