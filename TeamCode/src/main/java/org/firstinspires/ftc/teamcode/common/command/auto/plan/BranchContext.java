package org.firstinspires.ftc.teamcode.common.command.auto.plan;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * One decision point of a branched route plan.
 *
 * <p>The executing OpMode fills exactly one instance when a node's stored route reports
 * completion. A {@link BranchCondition} receives that snapshot and must not retain it:
 * plans are snapshot data, not live state.</p>
 */
public final class BranchContext {
    /** Field pose at the instant the decision is taken; never null. */
    public final Pose2D pose;
    /** Seconds since the OpMode was started. */
    public final double elapsedSeconds;
    /** Plan node whose route just finished. */
    public final String finishedNodeId;
    /** Stored route name of the node that just finished. */
    public final String finishedRouteName;
    /** Number of nodes finished so far, including the one that just finished. */
    public final int completedNodes;

    public BranchContext(Pose2D pose,
                         double elapsedSeconds,
                         String finishedNodeId,
                         String finishedRouteName,
                         int completedNodes) {
        this.pose = pose;
        this.elapsedSeconds = elapsedSeconds;
        this.finishedNodeId = finishedNodeId;
        this.finishedRouteName = finishedRouteName;
        this.completedNodes = completedNodes;
    }
}
