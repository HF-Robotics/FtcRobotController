package com.hfrobots.tnt.season2627.mechanisms;

import lombok.Getter;

public class LaunchDetector {

    public static final int LAUNCH_DETECT_VELOCITY_DIFF = 200;

    enum State {
        UNKNOWN,
        RUNNING,
        LAUNCHING,
        LAUNCHED,
        STOPPED;
    }

    private State currentState = State.UNKNOWN;

    int sampleCount;

    int samplesWithinConstantVelocityVarianceCount;

    @Getter
    int launchCount;

    double accumulatedVelocity;

    // Min: 1980.0 Average: 2331.372155287818
    public void consider(long timestampMs, double encoderVelocity) {
        State oldState = currentState;

        switch (currentState) {
            case UNKNOWN:
                if (encoderVelocity > 2000) {
                    accumulatedVelocity += encoderVelocity;
                    sampleCount++;

                    double currentMeanVelocity = accumulatedVelocity / sampleCount;
                    double variance = Math.abs(encoderVelocity - currentMeanVelocity);

                    if (variance <= 100) {
                        samplesWithinConstantVelocityVarianceCount++;

                        if (samplesWithinConstantVelocityVarianceCount > 25) {
                            currentState = State.RUNNING;
                        }
                    } else {
                        resetConstantVelocityTracking();
                    }
                } else if (encoderVelocity < 100) {
                    currentState = State.STOPPED;
                }

                break;

            case RUNNING:
                double currentMeanVelocity = getCurrentMeanVelocity();
                double difference = currentMeanVelocity - encoderVelocity;

                if (encoderVelocity < currentMeanVelocity && difference >= LAUNCH_DETECT_VELOCITY_DIFF) {
                    currentState = State.LAUNCHING;
                }

                break;

            case LAUNCHING:
                currentMeanVelocity = getCurrentMeanVelocity();

                difference = currentMeanVelocity - encoderVelocity;

                if (encoderVelocity < currentMeanVelocity && difference <= 400) {
                    currentState = State.UNKNOWN;
                    launchCount++;

                    resetConstantVelocityTracking();
                }

                break;
            case STOPPED:
                if (encoderVelocity > 200) {
                    currentState = State.UNKNOWN;
                }
        }
    }

    private void resetConstantVelocityTracking() {
        accumulatedVelocity = 0;
        sampleCount = 0;
        samplesWithinConstantVelocityVarianceCount = 0;
    }

    private double getCurrentMeanVelocity() {
        if (sampleCount == 0) {
            return 0;
        }

        double currentMeanVelocity;
        currentMeanVelocity = accumulatedVelocity / sampleCount;
        return currentMeanVelocity;
    }
}
