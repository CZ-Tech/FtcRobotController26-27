package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.common.command.auto.plan.BranchCondition;
import org.firstinspires.ftc.teamcode.common.command.auto.plan.RoutePlan;

/**
 * Template for a branched plan: run stored route A, then B1 or B2 depending on a condition.
 *
 * <p>The three route names below must exist in the robot's stored routes (the names shown in
 * the AzConductor route list). Nothing else has to change: the plan is compiled into the
 * OpMode, while the actual waypoints stay in the three independent route JSON bodies, which
 * can be edited from the web UI without recompiling.</p>
 *
 * <p>Copy this class, rename it and replace the route names and conditions to define a real
 * segment. Keeping it {@code @Disabled} hides the template from the Driver Station.</p>
 */
@Disabled
@Autonomous(name = "Branched Plan Example", group = "AzConductor")
public class BranchPlanExample extends MultiBranchedOpmode {

    @Override
    protected RoutePlan buildPlan() {
        return RoutePlan.builder("A")
                .name("example")
                .node("A", "route-A")
                    // Conditions are tried in declaration order; the first true one wins.
                    // Both the pose and the elapsed time are available, and a lambda may
                    // read robot/network state (gamepad, vision, subsystem) instead.
                    .when("ended left of x = 0",
                            ctx -> ctx.pose.getX(DistanceUnit.INCH) < 0,
                            "B1")
                    .when("still within 20 s",
                            BranchCondition.elapsedAtLeast(20.0),
                            "B2")
                    // Always provide a fallback: an unmatched node aborts the whole plan.
                    .otherwise("B2")
                // A node without edges ends the plan after its route completes.
                .node("B1", "route-B1")
                .node("B2", "route-B2")
                .build();
    }
}
