package com.hfrobots.tnt.season2627.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

public class VelocityViaVoltageController {
    // goBILDA 5203 1:1 6000 RPM Encoder Resolution
    private static final double TICKS_PER_REV = 28.0;

    // PIDF Constants (Change to @Config if using FTC Dashboard)
    public static double kS = 0.35;   // Static friction voltage
    public static double kV = 0.0045; // Velocity feedforward (Volts per tick/sec)
    public static double kP = 0.0020; // Proportional gain (Volts per tick/sec error)

    // Bang-Bang Threshold in Ticks/Sec (~115 ticks/sec = ~246 RPM on a 6000 RPM motor)
    public static double bangBangThresholdTicks = 115.0;

    // Acceptable RPM margin to consider the flywheel "at speed"
    public static double rpmTolerance = 75.0;

    private final DcMotorEx flywheelMotor;
    private final VoltageSensor batteryVoltageSensor;

    private double targetRPM = 0.0;

    public VelocityViaVoltageController(HardwareMap hardwareMap, String motorName, boolean reverseDirection) {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, motorName);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        if (reverseDirection) {
            flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        }

        // Grab the first available voltage sensor from the Control/Expansion Hub
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    /**
     * Call this once per loop cycle in TeleOp or Auto to update motor power.
     */
    public void update() {
        if (targetRPM <= 0.0) {
            flywheelMotor.setPower(0.0);
            return;
        }

        double targetTicksPerSec = rpmToTicksPerSec(targetRPM);
        double currentTicksPerSec = flywheelMotor.getVelocity();
        double error = targetTicksPerSec - currentTicksPerSec;

        // 1. BANG-BANG PHASE: Full power if tick error exceeds native threshold
        if (error > bangBangThresholdTicks) {
            flywheelMotor.setPower(1.0);
            return;
        }
        
        double feedforwardVolts = (kV * targetTicksPerSec) + kS;
        double proportionalVolts = kP * error;
        double outputVolts = feedforwardVolts + proportionalVolts;

        double batteryVoltage = batteryVoltageSensor.getVoltage();
        double motorPower = Range.clip(outputVolts / batteryVoltage, 0.0, 1.0);

        flywheelMotor.setPower(motorPower);
    }

    /**
     * Sets the desired flywheel speed in RPM. Set to 0 to coast down.
     */
    public void setTargetRPM(double rpm) {
        this.targetRPM = Math.max(0.0, rpm);
    }

    /**
     * Immediately stops powering the flywheel and lets it coast.
     */
    public void stop() {
        this.targetRPM = 0.0;
        flywheelMotor.setPower(0.0);
    }

    /**
     * Returns true when the flywheel is spinning within rpmTolerance of targetRPM.
     * Useful for automatically triggering your indexer/feeder!
     */
    public boolean isAtTargetSpeed() {
        return targetRPM > 0 && Math.abs(targetRPM - getCurrentRPM()) <= rpmTolerance;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getCurrentRPM() {
        return ticksPerSecToRpm(flywheelMotor.getVelocity());
    }

    private double rpmToTicksPerSec(double rpm) {
        return (rpm / 60.0) * TICKS_PER_REV;
    }

    private double ticksPerSecToRpm(double ticksPerSec) {
        return (ticksPerSec / TICKS_PER_REV) * 60.0;
    }
}