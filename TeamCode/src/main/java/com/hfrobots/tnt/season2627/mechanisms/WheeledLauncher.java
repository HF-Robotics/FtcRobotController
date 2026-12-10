/*
 Copyright (c) 2025 The Tech Ninja Team (https://ftc9929.com)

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
 */

package com.hfrobots.tnt.season2627.mechanisms;

import static com.ftc9929.corelib.Constants.LOG_TAG;

import android.util.Log;

import com.ftc9929.corelib.control.RangeInput;
import com.ftc9929.corelib.state.RunnableState;
import com.ftc9929.corelib.state.SequenceOfStates;
import com.ftc9929.corelib.state.State;
import com.ftc9929.corelib.state.StopwatchTimeoutSafetyState;
import com.google.common.base.Ticker;
import com.hfrobots.tnt.corelib.state.DelayState;
import com.hfrobots.tnt.corelib.task.PeriodicTask;
import com.hfrobots.tnt.season2627.driveteam.BiobuzzDriveTeamSignal;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.concurrent.TimeUnit;

public class WheeledLauncher implements PeriodicTask {

    private static final double LAUNCH_VELOCITY = 2000 ;

    private static final double LAUNCH_VELOCITY_AUTO = 1980 ;

    private static final double ACCEPTABLE_VELOCITY = 1900;

    private static double GATE_OPEN_POS = 0.27;
    private static double GATE_CLOSE_POS = 0;
    protected final DcMotorEx launcherMotor;

   // protected final Servo gateServo;

    protected final Servo gateServo;

    private double requestedVelocity = 0;

    private final Telemetry telemetry;

    private final LaunchDetector launchDetector = new LaunchDetector();

    private Servo speedIndicator;

    public WheeledLauncher(final HardwareMap hardwareMap,
                           final Telemetry telemetry,
                           final Ticker ticker) {
        launcherMotor = hardwareMap.get(DcMotorEx.class, "launcherMotor");
        launcherMotor.setVelocityPIDFCoefficients(135, 3, 0, 14);
        launcherMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        gateServo = hardwareMap.get(Servo.class, "gateServo");
        speedIndicator = hardwareMap.get(Servo.class, "speedIndicator");

        this.telemetry = telemetry;
    }

    public void adjustVelocity(final RangeInput adjustmentThrottle) {
        double adjustmentAmount = -adjustmentThrottle.getPosition();

        if (requestedVelocity < 0) {
            return;
        }

        if (adjustmentAmount != 0) {
            maybeSetLaunchVelocity(requestedVelocity + (adjustmentAmount * 4.0));
        }
    }

    public void openGate() {
        //if (isAtTargetVelocity()) {
            gateServo.setPosition(GATE_OPEN_POS);
        //gateServo.setPower(1);
        //}
    }

    public void closeGate(){
        gateServo.setPosition(GATE_CLOSE_POS);
        //gateServo.setPower(0);
    }

    public void launchVelocity() {
        maybeSetLaunchVelocity(LAUNCH_VELOCITY);
    }

    public void idleLaunchVelocity(){
        maybeSetLaunchVelocity(LAUNCH_VELOCITY*.2);
    }

    public void launchVelocityAuto() {
        maybeSetLaunchVelocity(LAUNCH_VELOCITY_AUTO);
    }

    public void stopLauncher() {
        closeGate();
        maybeSetLaunchVelocity(0);
    }

    public boolean isMoving() {
        return launcherMotor.getVelocity() > 50;
    }

    public boolean isAtTargetVelocity(boolean logIt) {
        double currentVelocity = launcherMotor.getVelocity();

        if (logIt) {
            Log.d(LOG_TAG, "Launcher req/cur vel: " + requestedVelocity + " / " + currentVelocity);
        }

        return Math.abs(requestedVelocity - currentVelocity) < 100;
    }


    private void maybeSetLaunchVelocity(final double velocity) {
        if (requestedVelocity != velocity) {
            requestedVelocity = velocity;
            launcherMotor.setVelocity(requestedVelocity);
        }
    }

    int countIndicatorChanged = 0;
    int oldLaunchCount = 0;

    double oldIndicatorPosition = 0;

    @Override
    public void periodicTask() {
        launchDetector.consider(0 , launcherMotor.getVelocity());
        int currentLaunchCount = launchDetector.getLaunchCount();

        if (!isMoving()) {
            speedIndicator.setPosition(BiobuzzDriveTeamSignal.VIOLET_LED);
        } else {
            if (isAtTargetVelocity(false)) {
                speedIndicator.setPosition(BiobuzzDriveTeamSignal.GREEN_LED);
            } else {
                speedIndicator.setPosition(BiobuzzDriveTeamSignal.ORANGE_LED);
            }
        }

        String currentVelocityIndicator = (isAtTargetVelocity(false) ? "*" : "") + launcherMotor.getVelocity();

        telemetry.addData("Launcher",  "req_vel %s - cur_vel %s - count %s",
                Double.toString(requestedVelocity),
                currentVelocityIndicator,
                Double.toString(currentLaunchCount));
    }

    class LauncherToSpeedState extends StopwatchTimeoutSafetyState {
        LauncherToSpeedState(final Telemetry telemetry) {
            super("Launcher to speed", telemetry, Ticker.systemTicker(), 4000);
        }

        @Override
        public State doStuffAndGetNextState() {
            if (isTimedOut()){
                return nextState;
            }

            if (isAtTargetVelocity(true)) {
                openGate();

                return nextState;
            }

            return this;
        }

        @Override
        public void resetToStart() {

        }
    }

    public void addLaunchStates(final SequenceOfStates sequenceOfStates) {
        final State startLauncher = new RunnableState("StartLauncher", telemetry,
                () -> launchVelocityAuto());

        final LauncherToSpeedState toSpeedState = new LauncherToSpeedState(telemetry);


        final State stopFeedingState = new RunnableState("Stop feeding", telemetry,
                () -> closeGate());

        final DelayState waitForLaunchState = new DelayState("waiting for launch", telemetry,
                10, TimeUnit.SECONDS);

        sequenceOfStates.addSequential(startLauncher);
        sequenceOfStates.addSequential(toSpeedState);
        sequenceOfStates.addSequential(waitForLaunchState);
        sequenceOfStates.addSequential(stopFeedingState);
    }

}