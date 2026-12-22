package com.hfrobots.tnt.season2627.mechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

@TeleOp(name = "Shooter TeleOp")
public class ShooterTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Enable manual bulk caching on all hubs for fast loop times
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Initialize your reusable subsystem
        VelocityViaVoltageController flywheel = new VelocityViaVoltageController(hardwareMap, "launcherMotor", false);

        waitForStart();

        while (opModeIsActive()) {
            // Clear bulk cache at the start of every loop
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }

            // Set speeds with buttons
            if (gamepad1.a) {
                flywheel.setTargetRPM(4500.0); // High goal speed
            } else if (gamepad1.b) {
                flywheel.setTargetRPM(3200.0); // Low goal / pass speed
            } else if (gamepad1.x) {
                flywheel.stop();               // Spin down
            }

            // Always call update() once per loop!
            flywheel.update();

            // Example: Auto-feed when the wheel reaches target speed and driver holds Right Trigger
            if (gamepad1.right_trigger > 0.5 && flywheel.isAtTargetSpeed()) {
                // feederServo.setPosition(FEED_POS);
            }

            telemetry.addData("Target RPM", "%.0f", flywheel.getTargetRPM());
            telemetry.addData("Current RPM", "%.0f", flywheel.getCurrentRPM());
            telemetry.addData("Ready to Shoot", flywheel.isAtTargetSpeed());
            telemetry.update();
        }
    }
}