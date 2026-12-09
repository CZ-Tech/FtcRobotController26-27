package org.firstinspires.ftc.teamcode.opmode.auto;

import android.util.Log;

import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.command.auto.RouteRunner;
import org.firstinspires.ftc.teamcode.common.command.auto.SplineTrajectoryLoader;
import org.firstinspires.ftc.teamcode.common.command.auto.plan.BranchContext;
import org.firstinspires.ftc.teamcode.common.command.auto.plan.RouteGeometry;
import org.firstinspires.ftc.teamcode.common.command.auto.plan.RoutePlan;
import org.firstinspires.ftc.teamcode.common.network.ExecutionStateStore;
import org.firstinspires.ftc.teamcode.common.network.RobotNetworkService;
import org.firstinspires.ftc.teamcode.common.network.RobotNetworkV2;
import org.firstinspires.ftc.teamcode.common.network.RouteRepository;
import org.firstinspires.ftc.teamcode.common.opmode.RobotLinearOpMode;
import org.json.JSONException;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * One Autonomous OpMode that runs a <em>branched plan</em> over several stored routes.
 *
 * <p>Instead of the single fixed route of {@link RouteAutoOpMode}, a plan is a graph: every
 * node is one route already persisted in {@code RouteStore}, and every outgoing edge carries
 * a {@link org.firstinspires.ftc.teamcode.common.command.auto.plan.BranchCondition}. After a
 * node's route completes, the conditions are evaluated in declaration order and the first
 * passing edge becomes the next node. A node without edges ends the plan.</p>
 *
 * <pre>
 * &#64;Autonomous(name = "Auto: blue sleeve", group = "AzConductor")
 * public class BlueSleeveAuto extends MultiBranchedOpmode {
 *     &#64;Override protected RoutePlan buildPlan() {
 *         return RoutePlan.builder("A")
 *                 .node("A", "route-A")
 *                     .when("sleeve is blue", ctx -&gt; sleeveIsBlue(), "B1")
 *                     .otherwise("B2")
 *                 .node("B1", "route-B1")
 *                 .node("B2", "route-B2")
 *                 .build();
 *     }
 * }
 * </pre>
 *
 * <p>Execution is built on {@link RouteRunner}: each node is one blocking
 * {@code runner.runJson(...)} call, so this class is a thin decision loop around the same
 * primitive an ordinary OpMode can call directly.</p>
 *
 * <h2>Contract</h2>
 * <ul>
 *     <li>All route JSON bodies are snapshotted during INIT. Editing a stored route while
 *     the plan runs never changes the running plan.</li>
 *     <li>The first node keeps its authored anchor: that is what establishes the field
 *     frame, exactly like the single-route OpMode. Every later node is re-anchored by the
 *     runner to the robot's actual pose, so independently authored JSON files compose
 *     without having to share an endpoint (see {@link RouteGeometry#reanchor}).</li>
 *     <li>A junction waits until all commands started by the finished node are idle, then
 *     evaluates the conditions. The runner deliberately does <em>not</em> seal the command
 *     tasks; sealing is final and happens only when the terminal node completes.</li>
 *     <li>Any failure aborts the whole plan - unparseable route, tracker failure, rejected
 *     command batch, unmatched branch or a throwing condition. There is no silent default.</li>
 * </ul>
 */
public abstract class MultiBranchedOpmode extends RobotLinearOpMode {
    private static final String TAG = "MultiBranchedOpMode";

    private RobotNetworkV2 network;
    private RoutePlan plan;
    private RouteRunner runner;
    /** Route name to route body, snapshotted during INIT. */
    private final Map<String, String> jsonByRoute = new LinkedHashMap<>();
    /** Last edge taken, shown on telemetry. */
    private String lastDecision = "-";

    /**
     * Build the branching graph during INIT.
     *
     * <p>Called once, after {@link #robot} is initialized and before {@code waitForStart()},
     * so implementations may read sensors, the gamepad or the stored route list through
     * {@code RobotNetworkService.get().routes}. Return a plan; the JSON bodies it references
     * are snapshotted by this class immediately afterwards.</p>
     */
    protected abstract RoutePlan buildPlan();

    @Override
    protected void runRobotOpMode() throws InterruptedException {
        network = RobotNetworkService.get();

        try {
            plan = buildPlan();
        } catch (RuntimeException e) {
            Log.e(TAG, "Invalid branched plan", e);
            telemetry.addData("Error", "invalid plan: " + e.getMessage());
            telemetry.update();
            requestOpModeStop();
            return;
        }
        if (plan == null) {
            telemetry.addData("Error", "buildPlan() returned null");
            telemetry.update();
            requestOpModeStop();
            return;
        }

        if (!snapshotRoutes()) return;

        runner = RouteRunner.create(robot);
        runner.extraTelemetry(() -> {
            telemetry.addData("Plan", plan.name());
            telemetry.addData("Decision", lastDecision);
        });

        int junctionWarnings = reportJunctions();
        telemetry.addData("Plan", plan.name());
        telemetry.addData("Nodes", plan.size());
        telemetry.addData("Start", plan.start().id + " -> " + plan.start().routeName);
        if (junctionWarnings > 0) telemetry.addData("Junctions", junctionWarnings + " warning(s)");
        telemetry.addData("Status", "initialized; waiting for start");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) {
            runner.close();
            return;
        }

        String nodeId = plan.start().id;
        long startNanos = System.nanoTime();
        int completedNodes = 0;
        String failure = null;
        boolean finished = false;

        try {
            while (opModeIsActive()) {
                RoutePlan.Node node = plan.node(nodeId);
                String label = plan.name() + "/" + node.id;

                // One node is one blocking route run; the runner also waits for the node's
                // commands, which is exactly the junction semantics a decision needs.
                SplineTrajectoryLoader.ExecutionResult result =
                        runner.runJson(label, jsonByRoute.get(node.routeName), true);

                if (result.status != SplineTrajectoryLoader.ExecutionStatus.COMPLETED) {
                    if (opModeIsActive()) {
                        failure = "node '" + node.id + "' stopped: " + result;
                    }
                    break;
                }
                completedNodes++;

                if (node.terminal()) {
                    // Only the terminal node seals the managed tasks; after that no further
                    // waypoint command can be submitted this run.
                    robot.subsystem.finishCommands();
                    network.execution.publish(ExecutionStateStore.State.IDLE, 0, label);
                    finished = true;
                    requestOpModeStop();
                    break;
                }

                BranchContext context = new BranchContext(
                        runner.pose(),
                        (System.nanoTime() - startNanos) / 1e9,
                        node.id,
                        node.routeName,
                        completedNodes);
                RoutePlan.Branch chosen;
                try {
                    chosen = plan.select(node.id, context);
                } catch (RuntimeException e) {
                    failure = "a branch condition of node '" + node.id + "' threw: " + e;
                    break;
                }
                if (chosen == null) {
                    failure = "node '" + node.id
                            + "' finished but no branch condition matched";
                    break;
                }
                lastDecision = node.id + " -> " + chosen.targetId
                        + " (" + chosen.label + ")";
                Log.i(TAG, "branch " + lastDecision);
                nodeId = chosen.targetId;
            }
        } catch (RouteRunner.RouteFailure e) {
            failure = e.getMessage();
            Log.e(TAG, "Plan '" + plan.name() + "' aborted", e);
        } finally {
            runner.close();
        }

        telemetry.addData("Plan", plan.name());
        telemetry.addData("Decision", lastDecision);
        if (failure != null) {
            telemetry.addData("Aborted", failure);
            telemetry.update();
            requestOpModeStop();
            Log.e(TAG, "Plan '" + plan.name() + "' aborted: " + failure);
        } else if (finished) {
            telemetry.addData("Status", "plan complete after " + completedNodes + " node(s)");
            telemetry.update();
            Log.i(TAG, "Plan '" + plan.name() + "' completed after " + completedNodes + " node(s)");
        } else {
            telemetry.addData("Status", "stopped after " + completedNodes + " node(s)");
            telemetry.update();
            Log.i(TAG, "Plan '" + plan.name() + "' stopped after " + completedNodes + " node(s)");
        }
    }

    /**
     * Copy every referenced route body before START, so a later PUT against the same route
     * cannot change a plan that is already configured. Returns false after reporting when a
     * referenced route does not exist.
     */
    private boolean snapshotRoutes() {
        jsonByRoute.clear();
        List<String> missing = new ArrayList<>();
        for (String routeName : plan.routeNames()) {
            RouteRepository.Entry entry = network.routes.get(routeName);
            if (entry == null) {
                missing.add(routeName);
            } else {
                jsonByRoute.put(routeName, entry.json);
            }
        }
        if (missing.isEmpty()) return true;

        Log.e(TAG, "Plan '" + plan.name() + "' references missing routes " + missing);
        telemetry.addData("Plan", plan.name());
        telemetry.addData("Error", "missing stored route(s): " + missing);
        telemetry.update();
        requestOpModeStop();
        return false;
    }

    /**
     * Report, at INIT, how far apart each junction's stored endpoints are.
     *
     * <p>This is informational: the runner re-anchors the next route at the actual pose, so
     * the plan still runs. A large gap usually means the two routes were authored from
     * different start poses and the entry segment will therefore differ from the drawing.</p>
     *
     * @return number of junctions that exceeded the warning thresholds
     */
    private int reportJunctions() {
        int warnings = 0;
        for (RoutePlan.Node node : plan.nodes()) {
            RouteGeometry.Point last;
            try {
                last = RouteGeometry.lastPoint(jsonByRoute.get(node.routeName));
            } catch (JSONException e) {
                Log.w(TAG, "route '" + node.routeName + "' is unreadable: " + e.getMessage());
                continue;
            }
            if (last == null) continue;

            for (RoutePlan.Branch branch : node.branches) {
                RoutePlan.Node target = plan.node(branch.targetId);
                try {
                    RouteGeometry.Point first =
                            RouteGeometry.firstPoint(jsonByRoute.get(target.routeName));
                    if (first == null) continue;
                    double position = RouteGeometry.positionError(last, first);
                    double heading = RouteGeometry.headingErrorDeg(last, first);
                    if (position > Globals.Auto.BRANCH_JOIN_WARN_IN
                            || heading > Globals.Auto.BRANCH_JOIN_WARN_DEG) {
                        warnings++;
                        Log.w(TAG, "junction " + node.id + " (" + node.routeName + ") -> "
                                + target.id + " (" + target.routeName + "): stored endpoints differ by "
                                + String.format(Locale.ROOT, "%.1f in / %.1f deg", position, heading)
                                + "; the next route is re-anchored at the actual pose");
                    }
                } catch (JSONException e) {
                    Log.w(TAG, "route '" + target.routeName + "' is unreadable: " + e.getMessage());
                }
            }
        }
        return warnings;
    }
}
