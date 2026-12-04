
package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.Hardware;

@Config
public class LauncherBun {

    private final DcMotorEx m1, m2;

    // PID / Feedforward
    public static double kP = 0.003;
    public static double kD = 0.0001;
    public static double kV = 0.00046;

    // Motor configuration
    public static boolean reverseMotor1 = false, reverseMotor2 = true;
    public static double maxPower = 1.0;

    // Velocity filtering (0 = no change, 1 = no smoothing)
    public static double filterValue = 1;

    // Voltage compensation
    public static double nominalVoltage = 12.0;
    public static double voltageFilterAlpha = 0.15;
    public static double minValidVoltage = 9.0;
    public static double maxValidVoltage = 15.0;

    // Optional output slew rate (0 = disabled)
    public static double maxPowerRisePerSecond = 0.0;

    // Other configuration
    public static double errorInVel = 20.0;
    public static double currentAlert = 1.4;

    public double targetVelocity = 0.0;
    public double currentVelocity = 0.0;
    public double rawVelocity = 0.0;

    public double pidPower = 0.0;
    public double ffPower = 0.0;
    public double outputPower = 0.0;
    public double filteredVoltage = 12.0;
    public double voltageComp = 1.0;

    private boolean pidOn = false;
    private boolean velocityInitialized = false;
    private boolean voltageInitialized = false;

    // Median filter history
    private double vel1 = 0.0;
    private double vel2 = 0.0;
    private double vel3 = 0.0;

    private double previousVelocity = 0.0;
    private long previousTime = 0;

    public LauncherBun(HardwareMap hardwareMap) {

        m1 = hardwareMap.get(
                DcMotorEx.class,
                Hardware.LAUNCHER1
        );

        m1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        m1.setDirection(reverseMotor1
                ? DcMotor.Direction.REVERSE
                : DcMotor.Direction.FORWARD);

        m1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m1.setCurrentAlert(currentAlert, CurrentUnit.AMPS);

        m2 = hardwareMap.get(
                DcMotorEx.class,
                Hardware.LAUNCHER2
        );

        m2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        m2.setDirection(reverseMotor2
                ? DcMotor.Direction.REVERSE
                : DcMotor.Direction.FORWARD);

        m2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m2.setCurrentAlert(currentAlert, CurrentUnit.AMPS);

        filteredVoltage = nominalVoltage;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double median(double a, double b, double c) {
        return Math.max(
                Math.min(a, b),
                Math.min(Math.max(a, b), c)
        );
    }

    private void updateVelocity() {

        // Read encoder exactly once per update
        double measurement = -m1.getVelocity();

        if (!Double.isFinite(measurement)) {
            return;
        }

        rawVelocity = measurement;

        if (!velocityInitialized) {
            vel1 = measurement;
            vel2 = measurement;
            vel3 = measurement;

            currentVelocity = measurement;
            previousVelocity = measurement;

            velocityInitialized = true;
            return;
        }

        // Shift median filter history
        vel3 = vel2;
        vel2 = vel1;
        vel1 = measurement;

        double medianVelocity = median(vel1, vel2, vel3);

        // Exponential low-pass filter
        double alpha = clamp(filterValue, 0.0, 1.0);

        currentVelocity += alpha *
                (medianVelocity - currentVelocity);
    }

    private void updateVoltage(double robotVoltage) {

        if (!Double.isFinite(robotVoltage)
                || robotVoltage < minValidVoltage
                || robotVoltage > maxValidVoltage) {
            return;
        }

        if (!voltageInitialized) {
            filteredVoltage = robotVoltage;
            voltageInitialized = true;
            return;
        }

        double alpha = clamp(voltageFilterAlpha, 0.0, 1.0);

        filteredVoltage += alpha *
                (robotVoltage - filteredVoltage);
    }

    public void update(double robotVoltage) {

        if (!pidOn) {
            return;
        }

        long now = System.nanoTime();

        double dt = previousTime == 0
                ? 0.0
                : (now - previousTime) / 1e9;

        previousTime = now;

        updateVelocity();
        updateVoltage(robotVoltage);

        // Velocity error
        double error = targetVelocity - currentVelocity;

        // Proportional term
        double p = kP * error;

        // Derivative on measurement
        double d = 0.0;

        if (dt > 0.001 && dt < 0.25) {

            double acceleration =
                    (currentVelocity - previousVelocity) / dt;

            d = -kD * acceleration;
        }

        previousVelocity = currentVelocity;

        pidPower = p + d;

        // Velocity feedforward
        ffPower = kV * targetVelocity;

        // Voltage compensation
        voltageComp = nominalVoltage /
                Math.max(filteredVoltage, 1.0);

        double power = (ffPower + pidPower) * voltageComp;

        // Launcher is designed to spin in one direction
        power = clamp(power, 0.0, clamp(maxPower, 0.0, 1.0));

        // Optional slew rate for increasing power
        if (maxPowerRisePerSecond > 0.0
                && dt > 0.0 && dt < 0.25) {

            double maxIncrease = maxPowerRisePerSecond * dt;

            power = Math.min(
                    power,
                    outputPower + maxIncrease
            );
        }

        outputPower = power;
        m1.setPower(outputPower);
        m2.setPower(outputPower);
    }


    public void updateBangBang(double targetVelocity) {

        pidOn = false;

        currentVelocity = -m1.getVelocity();
        rawVelocity = currentVelocity;

        double power = currentVelocity < targetVelocity
                ? 0.67
                : 0.0;

        outputPower = power;
        m1.setPower(power);
        m2.setPower(power);

        // Reset measurement history before returning to PID
        velocityInitialized = false;
        previousTime = 0;
    }

    public double getCurrentVel() {
        // Return cached filtered velocity
        return currentVelocity;
    }

    public double getRawVelocity() {
        return rawVelocity;
    }

    public boolean spike() {
        return m1.isOverCurrent() && m2.isOverCurrent();
    }

    public void setPower(double power) {
        outputPower = clamp(power, -1.0, 1.0);
        m1.setPower(outputPower);
        m2.setPower(outputPower);
    }

    public void setTargetVelocity(double targetVelocity) {

        if (!Double.isFinite(targetVelocity)) {
            return;
        }

        if (!pidOn) {
            previousTime = 0;
            velocityInitialized = false;
        }

        this.targetVelocity = Math.max(0.0, targetVelocity);
        pidOn = true;
    }

    public void stop() {

        pidOn = false;

        targetVelocity = 0.0;
        pidPower = 0.0;
        ffPower = 0.0;
        outputPower = 0.0;

        previousTime = 0;
        velocityInitialized = false;

        m1.setPower(0.0);
        m2.setPower(0.0);
    }

    public boolean isAtTargetVelocity() {
        return isAtTargetVelocity(errorInVel);
    }

    public boolean isAtTargetVelocity(double error) {
        return pidOn
                && velocityInitialized
                && Math.abs(targetVelocity - currentVelocity)
                < error;
    }
}
