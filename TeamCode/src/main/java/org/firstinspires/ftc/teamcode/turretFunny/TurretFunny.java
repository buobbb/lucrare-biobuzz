package org.firstinspires.ftc.teamcode.turretFunny;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.teamcode.config.Hardware;
import org.firstinspires.ftc.teamcode.utils.LowPassFilter;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.utils.PIDController;


@Config
public class TurretFunny {
    public DcMotorEx m, encoder;
    LowPassFilter filter;
    public static double filterValue = 0.7;
    public int targetPosition = 0, currentPosition = 0;
    public double targetVelocity = 0; // ticks/s
    public PIDController pidController, pidController2;
    public double pidPower = 0;
    boolean pidOn = true;
    public static boolean reverseMotor = false, reverseEncoder = false;
    public static double kP = 0.0009, kI = 0, kD = 0.00002;
    public static double kP2 = 0.00122, kI2 = 0, kD2 = 0.000025;
    public static double ff1 = 0, ff2 = 0;
    public static double kS = 0.02, kSDeadband = 2;
    public static double kV = 0; // putere per tick/s; 0 = dezactivat
    public static double pidSwitchThreshold = 200;
    public static boolean useGainSwitch = true;
    public static double nominalVoltage = 12.0;
    public boolean tuning = false;

    public TurretFunny(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /** resetEncoder = false pastreaza pozitia din autonom in TeleOp. */
    public TurretFunny(HardwareMap hardwareMap, boolean resetEncoder) {
        filter = new LowPassFilter(filterValue, 0);
        m = hardwareMap.get(DcMotorEx.class, Hardware.TURRET_MOTOR);
        encoder = hardwareMap.get(DcMotorEx.class, Hardware.TURRET_ENCODER);

        if (resetEncoder) encoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        encoder.setDirection(reverseEncoder ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);

        m.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m.setDirection(reverseMotor ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);

        MotorConfigurationType type = m.getMotorType().clone();
        type.setAchieveableMaxRPMFraction(1.0);
        m.setMotorType(type);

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
        currentPosition = -encoder.getCurrentPosition();

        if (pidOn) {
            double error = targetPosition - currentPosition;

            // Ambele ruleaza ca sa nu ramana cu stare veche la comutare.
            double far = pidController.calculate(targetPosition, currentPosition);
            double near = pidController2.calculate(targetPosition, currentPosition);
            pidPower = (useGainSwitch && Math.abs(error) <= pidSwitchThreshold) ? near : far;

            pidPower += kV * targetVelocity;
            if (Math.abs(error) > kSDeadband) pidPower += kS * Math.signum(error);

            pidPower *= nominalVoltage / robotVoltage;
            pidPower = MathUtils.clamp(pidPower, -1.0, 1.0);
            m.setPower(pidPower);
        } else {
            m.setPower(0);
        }
    }
}