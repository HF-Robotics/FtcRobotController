/**
 Copyright (c) 2016 HF Robotics (http://www.hfrobots.com)
 Permission is hereby granted, free of charge, to any person obtaining a copy
 of this software and associated documentation files (the "Software"), to deal
 in the Software without restriction, including without limitation the rights
 to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 copies of the Software, and to permit persons to whom the Software is
 furnished to do so, subject to the following conditions:
 The above copyright notice and this permission notice shall be included in all
 copies or substantial portions of the Software.
 THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 SOFTWARE.
 **/

package com.hfrobots.tnt.util;

import com.ftc9929.corelib.control.DebouncedButton;
import com.ftc9929.corelib.control.NinjaGamePad;
import com.google.common.base.Stopwatch;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * An OpMode that allows you to test any/all of the motors on a robot
 *
 * left stick (y) - set motor power (when not running to position)
 * right stick (y) - increment/decrement relative target position
 * left bumper - toggle float/brake power mode
 * right bumper - switch motors
 * a button - run to desired relative position using encoders
 */
@TeleOp(name="Dual Motor Velocity Tester", group="Utilities")
public class DualMotorVelocityTester extends OpMode {
    private DcMotorEx motor1;

    private DcMotorEx motor2;

    private double targetVelocity = 0.0D;

    private DebouncedButton bButton;

    private DebouncedButton dpadUp;

    private DebouncedButton dpadDown;

    private Stopwatch stopwatch = Stopwatch.createUnstarted();

    @Override
    public void init() {
        NinjaGamePad ninjaGamePad = new NinjaGamePad(gamepad1);

        bButton = new DebouncedButton(ninjaGamePad.getBButton());
        dpadUp = new DebouncedButton(ninjaGamePad.getDpadUp());
        dpadDown = new DebouncedButton(ninjaGamePad.getDpadDown());
        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");
        motor1.setDirection(DcMotorSimple.Direction.FORWARD);
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);
        targetVelocity = 0;
    }

    @Override
    public void loop() {
        if (dpadUp.getRise()) {
            targetVelocity += 100;
        }

        if (dpadDown.getRise()) {
            targetVelocity -= 100;
        }

        if (bButton.getRise()) {
            targetVelocity = 0;
        }

        motor1.setVelocity(targetVelocity);
        motor2.setVelocity(targetVelocity);

        updateTelemetry();
    }

    protected void updateTelemetry() {
        double vel1 = motor1.getVelocity();
        double vel2 = motor2.getVelocity();

        telemetry.addData("motor ",  "tV %.2f : cV1 %.2f cV2 %.2f",
                targetVelocity,
                vel1,
                vel2);
        updateTelemetry(telemetry);
    }
}