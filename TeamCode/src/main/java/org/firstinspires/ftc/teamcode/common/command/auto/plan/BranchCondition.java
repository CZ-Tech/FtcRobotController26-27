package org.firstinspires.ftc.teamcode.common.command.auto.plan;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Guards one outgoing edge of a {@link RoutePlan}.
 *
 * <p>Evaluated on the OpMode control thread at the decision point, in declaration order;
 * the first passing condition wins. Implementations must be cheap and free of side
 * effects. A lambda may capture {@code robot} or the network service to inspect alliance,
 * gamepad, vision or subsystem state, for example:</p>
 *
 * <pre>
 * .when("sleeve is blue", ctx -&gt; robot.vision.latestSleeve() == Sleeve.BLUE, "B-blue")
 * </pre>
 */
@FunctionalInterface
public interface BranchCondition {
    boolean test(BranchContext context);

    /** Unconditional guard; prefer {@code RoutePlan.Builder.NodeBuilder.otherwise}. */
    BranchCondition ALWAYS = context -> true;
    /** Never taken; useful to disable an edge without deleting it. */
    BranchCondition NEVER = context -> false;

    /** True once the OpMode has been running for at least {@code seconds}. */
    static BranchCondition elapsedAtLeast(double seconds) {
        return context -> context.elapsedSeconds >= seconds;
    }

    /** True when the field pose is within {@code radiusIn} of the given point. */
    static BranchCondition poseWithin(double xIn, double yIn, double radiusIn) {
        return context -> {
            if (context.pose == null) return false;
            double dx = context.pose.getX(DistanceUnit.INCH) - xIn;
            double dy = context.pose.getY(DistanceUnit.INCH) - yIn;
            return Math.hypot(dx, dy) <= radiusIn;
        };
    }

    /** True when the field heading is within {@code toleranceDeg} of {@code headingDeg}. */
    static BranchCondition headingNear(double headingDeg, double toleranceDeg) {
        return context -> {
            if (context.pose == null) return false;
            return Math.abs(wrapDegrees(context.pose.getHeading(AngleUnit.DEGREES) - headingDeg))
                    <= toleranceDeg;
        };
    }

    /** True when every supplied condition is true. */
    static BranchCondition all(BranchCondition... conditions) {
        if (conditions == null || conditions.length == 0) return ALWAYS;
        return context -> {
            for (BranchCondition condition : conditions) {
                if (condition == null || !condition.test(context)) return false;
            }
            return true;
        };
    }

    /** True when any supplied condition is true; no conditions means never. */
    static BranchCondition any(BranchCondition... conditions) {
        if (conditions == null || conditions.length == 0) return NEVER;
        return context -> {
            for (BranchCondition condition : conditions) {
                if (condition != null && condition.test(context)) return true;
            }
            return false;
        };
    }

    static double wrapDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped > 180.0) wrapped -= 360.0;
        if (wrapped < -180.0) wrapped += 360.0;
        return wrapped;
    }
}
