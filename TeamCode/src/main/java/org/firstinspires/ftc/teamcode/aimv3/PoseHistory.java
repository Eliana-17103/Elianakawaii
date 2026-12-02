package org.firstinspires.ftc.teamcode.aimv3;

import java.util.ArrayDeque;

/**
 * Independent of vision; retains only recent raw odometry, with wrapped heading interpolation.
 */
public final class PoseHistory {
    private static final class Sample {
        final long timestampNs;
        final ShotSolver.State state;

        Sample(long timestampNs, ShotSolver.State state) {
            this.timestampNs = timestampNs;
            this.state = state;
        }
    }

    private final ArrayDeque<Sample> samplesQueue = new ArrayDeque<>();

    public void clear() {
        samplesQueue.clear();
    }

    public void add(long timestampNs, ShotSolver.State state) {
        if (!state.finite()) return;
        if (!samplesQueue.isEmpty() && timestampNs <= samplesQueue.getLast().timestampNs) return;
        samplesQueue.add(new Sample(timestampNs, state));
        while (samplesQueue.size() > 512 || timestampNs - samplesQueue.getFirst().timestampNs > 1_000_000_000L) samplesQueue.removeFirst();
    }

    public ShotSolver.State at(long targetTimestampNs) {
        if (samplesQueue.isEmpty() || targetTimestampNs < samplesQueue.getFirst().timestampNs || targetTimestampNs > samplesQueue.getLast().timestampNs) return null;
        Sample prev = samplesQueue.getFirst();
        for (Sample next : samplesQueue) {
            if (next.timestampNs == targetTimestampNs) return next.state;
            if (next.timestampNs > targetTimestampNs) {
                double alpha = (targetTimestampNs - prev.timestampNs) / (double) (next.timestampNs - prev.timestampNs);
                ShotSolver.State prevState = prev.state, nextState = next.state;
                return new ShotSolver.State(prevState.p.mul(1 - alpha).add(nextState.p.mul(alpha)), Vec.wrap(prevState.h + alpha * Vec.wrap(nextState.h - prevState.h)), prevState.v.mul(1 - alpha).add(nextState.v.mul(alpha)), prevState.omega * (1 - alpha) + nextState.omega * alpha);
            }
            prev = next;
        }
        return null;
    }
}
