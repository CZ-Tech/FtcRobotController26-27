package org.firstinspires.ftc.teamcode.common.command.auto;

import android.util.Log;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.command.auto.plan.RouteGeometry;
import org.firstinspires.ftc.teamcode.common.drive.MixedOdo;
import org.firstinspires.ftc.teamcode.common.network.ExecutionStateStore;
import org.firstinspires.ftc.teamcode.common.network.RobotNetworkService;
import org.firstinspires.ftc.teamcode.common.network.RobotNetworkV2;
import org.firstinspires.ftc.teamcode.common.network.RouteRepository;
import org.firstinspires.ftc.teamcode.common.network.SubsystemCommandBinding;
import org.json.JSONException;

/**
 * Executes one stored route as a blocking call, so an OpMode can just ask for a path.
 *
 * <p>Create the runner during INIT and call {@link #run(String)} after
 * {@code waitForStart()} whenever a path should be driven:</p>
 *
 * <pre>
 * private RouteRunner routes;
 *
 * &#64;Override protected void runRobotOpMode() throws InterruptedException {
 *     routes = RouteRunner.create(robot);   // INIT: resets odometry like the route OpMode
 *     telemetry.addLine("ready");
 *     telemetry.update();
 *     waitForStart();
 *
 *     routes.run("A");                      // blocks until A is driven and its commands are done
 *     if (robot.gamepad1.a) routes.run("B1");
 *     else routes.run("B2");
 *     routes.close();                       // final pose + NOT_READY state
 * }
 * </pre>
 *
 * <h2>Contract</h2>
 * <ul>
 *     <li>{@link #run(String)} returns only after the route's path has completed and, by
 *     default, after every command it started has finished. Pass {@code false} to return as
 *     soon as the path is done and let the commands keep running.</li>
 *     <li>The <em>first</em> run uses the route's own first frame to establish the field
 *     frame, exactly like a single-route OpMode. Every later run is re-anchored at the
 *     robot's actual pose ({@link RouteGeometry#reanchor}), so several independently
 *     authored routes can be chained without sharing an endpoint.</li>
 *     <li>While a route runs, the runner ticks the trajectory, dispatches waypoint commands,
 *     publishes the pose and execution state to the network API and refreshes telemetry.
 *     The caller must not run its own control loop concurrently.</li>
 *     <li>Failures throw {@link RouteFailure}: a missing route, a route that cannot be
 *     parsed or started, a movement failure, a rejected waypoint command or a failed command
 *     task. Stopping the OpMode during a run is not a failure; the run returns the loader
 *     result with a non-{@code COMPLETED} status.</li>
 *     <li>The runner never seals the subsystem tasks, so routes can be chained. Call
 *     {@code robot.subsystem.finishCommands()} only when no route will run again.</li>
 * </ul>
 */
public final class RouteRunner implements AutoCloseable {
    private static final String TAG = "RouteRunner";

    /** A route could not be executed; the OpMode may catch it to choose another path. */
    public static final class RouteFailure extends IllegalStateException {
        /** The route label that failed. */
        public final String routeName;

        public RouteFailure(String routeName, String message) {
            super(message);
            this.routeName = routeName;
        }

        public RouteFailure(String routeName, String message, Throwable cause) {
            super(message, cause);
            this.routeName = routeName;
        }
    }

    private final Robot robot;
    private final RobotNetworkV2 network;
    private final SplineDiagnostics diagnostics;
    private final MixedOdo.PinpointSample poseSample;
    private final SplineTracker tracker;
    private final SplineTrajectoryLoader loader;
    private final RouteCommandDispatcher commands;

    private Runnable extraTelemetry;
    private int startedRoutes;
    private boolean closed;

    private RouteRunner(Robot robot,
                        RobotNetworkV2 network,
                        SplineDiagnostics diagnostics,
                        MixedOdo.PinpointSample poseSample,
                        SplineTracker tracker,
                        SplineTrajectoryLoader loader,
                        RouteCommandDispatcher commands) {
        this.robot = robot;
        this.network = network;
        this.diagnostics = diagnostics;
        this.poseSample = poseSample;
        this.tracker = tracker;
        this.loader = loader;
        this.commands = commands;
    }

    /**
     * Build a runner for this OpMode run. Call during INIT, before {@code waitForStart()}:
     * the tracker resets odometry here, exactly like the single-route OpMode does.
     */
    public static RouteRunner create(Robot robot) {
        if (robot == null) throw new IllegalArgumentException("robot == null");
        RobotNetworkV2 network = RobotNetworkService.get();
        Globals.isPoseInitialized = true;

        SplineDiagnostics diagnostics = new SplineDiagnostics(Globals.Auto.LOGCAT_DIAGNOSTICS);
        MixedOdo.PinpointSample poseSample =
                diagnostics.enabled() ? new MixedOdo.PinpointSample() : null;
        SplineTracker tracker = new SplineTracker(robot, diagnostics);
        SplineTrajectoryLoader loader = new SplineTrajectoryLoader(tracker);
        // One waypoint list runs sequentially on one managed task; later points may overlap.
        RouteCommandDispatcher commands = RouteCommandDispatcher.forBatch(
                new SubsystemCommandBinding(robot.subsystem)::submitAll,
                network.commands);
        return new RouteRunner(robot, network, diagnostics, poseSample, tracker, loader, commands);
    }

    /** Extra lines added to telemetry before every update; use it for caller status. */
    public RouteRunner extraTelemetry(Runnable extra) {
        this.extraTelemetry = extra;
        return this;
    }

    /** Drive {@code routeName} to completion, waiting for its commands as well. */
    public SplineTrajectoryLoader.ExecutionResult run(String routeName) {
        return run(routeName, true);
    }

    /**
     * Drive one stored route to completion.
     *
     * @param waitForCommands also wait until every command started by the route has finished
     */
    public SplineTrajectoryLoader.ExecutionResult run(String routeName, boolean waitForCommands) {
        if (routeName == null || routeName.trim().isEmpty()) {
            throw new IllegalArgumentException("routeName is empty");
        }
        RouteRepository.Entry entry = network.routes.get(routeName);
        if (entry == null) {
            throw new RouteFailure(routeName, "no stored route named '" + routeName + "'");
        }
        return runJson(routeName, entry.json, waitForCommands);
    }

    /**
     * Drive one route body (already snapshotted by the caller) to completion.
     *
     * @param label short name used for telemetry and the network execution subject
     */
    public SplineTrajectoryLoader.ExecutionResult runJson(
            String label, String json, boolean waitForCommands) {
        if (closed) throw new IllegalStateException("runner is closed");
        if (label == null || label.trim().isEmpty()) label = "route";

        if (!robot.opMode.opModeIsActive()) {
            // The OpMode is not running; nothing to drive and no failure to report. Reset to
            // a terminal, non-completed state so the previous run's COMPLETED is not reused.
            loader.start("");
            return loader.getLastResult();
        }

        String body = json;
        if (startedRoutes > 0) {
            try {
                body = RouteGeometry.reanchor(json, pose());
            } catch (JSONException e) {
                throw new RouteFailure(label, "route '" + label
                        + "' cannot be re-anchored: " + e.getMessage(), e);
            }
        }

        SplineTrajectoryLoader.ExecutionResult started = loader.start(body);
        if (started.terminal()) {
            throw new RouteFailure(label, "route '" + label + "' did not start: " + started);
        }
        startedRoutes++;
        network.execution.publish(ExecutionStateStore.State.RUNNING, 0, label);
        if (diagnostics.enabled()) {
            diagnostics.event("RUNNER_START", System.nanoTime(), "route=" + label
                    + " odometry=" + robot.odo.statusDescription());
        }

        try {
            while (robot.opMode.opModeIsActive()) {
                try {
                    robot.subsystem.checkCommandFailure();
                } catch (RuntimeException e) {
                    throw new RouteFailure(label, "route '" + label
                            + "' command failed: " + e.getMessage(), e);
                }

                loader.setFailurePolicy(Globals.Auto.FAILURE_POLICY);
                loader.update();
                SplineTrajectoryLoader.TrajectoryEvent event;
                while ((event = loader.pollEvent()) != null) {
                    RouteCommandDispatcher.Result result = commands.dispatch(event);
                    if (RouteCommandDispatcher.fatal(result)) {
                        // Any dispatch failure aborts this route: no skip, no silent default.
                        throw new RouteFailure(label, "route '" + label + "' frame "
                                + event.frameIndex + " commands " + event.commands + " -> " + result);
                    }
                }

                if (!loader.isRunning()) {
                    if (loader.getStatus()
                            != SplineTrajectoryLoader.ExecutionStatus.COMPLETED) {
                        throw new RouteFailure(label,
                                "route '" + label + "' ended: " + loader.getLastResult());
                    }
                    break;
                }

                publishTick(label);
                robot.subsystem.update();
                robot.opMode.idle();
            }
        } finally {
            // A stopped OpMode or a thrown RouteFailure must never leave motor power on.
            if (loader.isRunning()) loader.cancel();
        }

        SplineTrajectoryLoader.ExecutionResult result = loader.getLastResult();
        if (result.status == SplineTrajectoryLoader.ExecutionStatus.COMPLETED) {
            publishTick(label);
            if (waitForCommands && !awaitCommands(label)) {
                // OpMode stopped while waiting: report what actually happened.
                network.execution.publish(ExecutionStateStore.State.NOT_READY, 0, null);
                return loader.getLastResult();
            }
            network.execution.publish(ExecutionStateStore.State.IDLE, 0, label);
            if (diagnostics.enabled()) {
                diagnostics.event("RUNNER_END", System.nanoTime(),
                        "route=" + label + " result=" + result);
            }
        } else {
            network.execution.publish(ExecutionStateStore.State.NOT_READY, 0, null);
        }
        return result;
    }

    /**
     * Wait for the route's commands without sealing the task owner.
     *
     * @return false when the OpMode stopped while waiting
     */
    private boolean awaitCommands(String label) {
        while (!robot.subsystem.commandsIdle()) {
            if (!robot.opMode.opModeIsActive()) return false;
            publishTick(label);
            robot.subsystem.update();
            robot.opMode.idle();
        }
        return true;
    }

    /** Current field pose; drives one odometry read. */
    public Pose2D pose() {
        return robot.odo.updateAndGetPosition(poseSample);
    }

    /** The spline loader state of the most recent run; useful for diagnostics. */
    public SplineTrajectoryLoader getLoader() {
        return loader;
    }

    private void publishTick(String label) {
        Pose2D pose = robot.odo.updateAndGetPosition(poseSample);
        network.runtime.publish(true, label,
                pose.getX(DistanceUnit.INCH),
                pose.getY(DistanceUnit.INCH),
                pose.getHeading(AngleUnit.DEGREES));
        if (diagnostics.enabled()) {
            diagnostics.publishedPose(network.runtime.latest(),
                    robot.odo.getLastRawFieldInput(), poseSample,
                    loader.getCurrentFrameIndex());
        }
        robot.telemetry.addData("Route", label);
        robot.telemetry.addData("Execution", network.execution.snapshot().state);
        robot.telemetry.addData("Frame", loader.getCurrentFrameIndex());
        if (extraTelemetry != null) extraTelemetry.run();
        robot.telemetry.update();
    }

    /**
     * Stop any running motion and publish the final inactive state.
     *
     * <p>Call once when the OpMode is done with routes; calling it again is harmless.</p>
     */
    @Override
    public void close() {
        if (closed) return;
        closed = true;
        Log.i(TAG, "Closing after " + startedRoutes + " route(s)");
        loader.cancel();
        tracker.stopMotor();
        network.execution.publish(ExecutionStateStore.State.NOT_READY, 0, null);
        try {
            Pose2D pose = robot.odo.updateAndGetPosition(poseSample);
            network.runtime.publish(false, null,
                    pose.getX(DistanceUnit.INCH),
                    pose.getY(DistanceUnit.INCH),
                    pose.getHeading(AngleUnit.DEGREES));
        } catch (Exception ignored) {
            network.runtime.publish(false, null, 0, 0, 0);
        }
        if (diagnostics.enabled()) {
            diagnostics.publishedPose(network.runtime.latest(),
                    robot.odo.getLastRawFieldInput(), poseSample,
                    loader.getCurrentFrameIndex());
        }
    }
}
