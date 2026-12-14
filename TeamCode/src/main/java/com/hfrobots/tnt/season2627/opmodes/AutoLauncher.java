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

package com.hfrobots.tnt.season2627.opmodes;

import static com.ftc9929.corelib.Constants.LOG_TAG;

import android.util.Log;

import com.ftc9929.corelib.state.SequenceOfStates;
import com.ftc9929.corelib.state.State;
import com.ftc9929.corelib.state.StateMachine;
import com.google.common.base.Ticker;
import com.hfrobots.tnt.season2324.Shared;
import com.hfrobots.tnt.season2627.mechanisms.WheeledLauncher;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import lombok.NonNull;

@TeleOp(name = "Auto launcher tester")
public class AutoLauncher extends OpMode {

    private Ticker ticker;

    private StateMachine stateMachine;

    private WheeledLauncher wheeledLauncher;


    @Override
    public void init() {
        Shared.withBetterErrorHandling(() -> {
            ticker = createAndroidTicker();

            stateMachine = new StateMachine(telemetry);

            wheeledLauncher = new WheeledLauncher(hardwareMap, telemetry, ticker);
        });
    }


    @Override
    public void start() {
        Shared.withBetterErrorHandling(() -> {
            super.start();

            setupStateMachine();
        });
    }

    public void stop() {
        Shared.withBetterErrorHandling(super::stop);
    }

    @Override
    public void init_loop() {
        updateTelemetry(telemetry);
    }

    private Ticker createAndroidTicker() {
        return new Ticker() {
            public long read() {
                return android.os.SystemClock.elapsedRealtimeNanos();
            }
        };
    }

    @Override
    public void loop() {
        try {
            stateMachine.doOneStateLoop();

            wheeledLauncher.periodicTask();

            if (gamepad1.aWasPressed()) {
                stateMachine = new StateMachine(telemetry);
                setupStateMachine();
            }

            if (gamepad1.bWasPressed()) {
                wheeledLauncher.stopLauncher();
            }

            telemetry.update(); // send all telemetry to the drivers' station
        } catch (Throwable t) {
            // Better logging than the FTC SDK provides :(
            Log.e(LOG_TAG, "Exception during state machine", t);

            if (t instanceof RuntimeException) {
                throw (RuntimeException) t;
            }

            RuntimeException rte = new RuntimeException();
            rte.initCause(t);

            throw rte;
        }
    }

    private void setupStateMachine() {

        final SequenceOfStates steps = new SequenceOfStates(ticker, telemetry);

        wheeledLauncher.addLaunchStates(steps);
        stateMachine.addSequence(steps);
    }

    class DoneState extends State {

        private boolean issuedStop = false;

        public DoneState(@NonNull String name, Telemetry telemetry) {
            super(name, telemetry);
        }

        @Override
        public State doStuffAndGetNextState() {
            if (!issuedStop) {
                if (wheeledLauncher != null) {
                    wheeledLauncher.stopLauncher();
                }

                issuedStop = true;
            }

            return nextState;
        }

        @Override
        public void resetToStart() {
            issuedStop = false;
        }
    }
}