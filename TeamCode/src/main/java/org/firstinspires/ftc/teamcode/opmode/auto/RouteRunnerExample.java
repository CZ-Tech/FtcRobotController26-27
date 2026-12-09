package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.common.command.auto.RouteRunner;
import org.firstinspires.ftc.teamcode.common.command.auto.RouteSelector;
import org.firstinspires.ftc.teamcode.common.network.RobotNetworkService;
import org.firstinspires.ftc.teamcode.common.opmode.RobotLinearOpMode;

/**
 * Example: drive stored routes from an OpMode, choosing the next one from a priority table.
 *
 * <p>After route {@code A} the robot can continue on one of five stored routes. Instead of
 * nesting {@code if}/{@code else} (or a growing {@code switch}), the candidates are listed
 * once with {@link RouteSelector}: the first matching rule wins, and {@code otherwise} is a
 * required explicit fallback. Adding a sixth candidate is one more {@code .when(...)} line.</p>
 *
 * <h2>What to remember</h2>
 * <ol>
 *     <li>Create the runner in INIT: {@code RouteRunner.create(robot)} resets odometry, so it
 *     must happen before {@code waitForStart()}.</li>
 *     <li>Call {@code run(name)} only after START. It blocks until the path is driven and the
 *     route's commands have finished.</li>
 *     <li>The first run uses the route's own start pose (place the robot there); later runs
 *     are re-anchored at the actual pose, so A does not have to end exactly where B starts.</li>
 *     <li>A failure throws {@link RouteRunner.RouteFailure}; do not hide it.</li>
 *     <li>Always {@code close()} in {@code finally}: it stops the drivetrain and publishes
 *     the final pose and execution state.</li>
 * </ol>
 */
@Autonomous(name = "Runner Example", group = "AzConductor")
public class RouteRunnerExample extends RobotLinearOpMode {
    /** Replace with the names shown in the route list. */
    private static final String ROUTE_A = "A";
    private static final String ROUTE_LEFT = "B-left";
    private static final String ROUTE_CENTER = "B-center";
    private static final String ROUTE_RIGHT = "B-right";
    private static final String ROUTE_PARK = "park";
    private static final String ROUTE_SAFE = "safe";

    private static final String[] REQUIRED_ROUTES = {
            ROUTE_A, ROUTE_LEFT, ROUTE_CENTER, ROUTE_RIGHT, ROUTE_PARK, ROUTE_SAFE
    };

    /** Whatever discrete result the robot decided on; NONE means "not detected". */
    private enum Detection { NONE, LEFT, CENTER, RIGHT }

    private RouteRunner routes;
    private Detection detection = Detection.NONE;
    private String nextRoute = "-";

    @Override
    protected void runRobotOpMode() throws InterruptedException {
        // 1) INIT: validate every route name up front; a typo otherwise only surfaces when
        //    the run starts, which is the worst moment.
        if (!verifyRoutes()) return;

        // 2) INIT: create the runner. It resets odometry and owns the drivetrain while a
        //    route runs, exactly like the single-route OpMode does.
        routes = RouteRunner.create(robot);
        routes.extraTelemetry(() -> {
            telemetry.addData("Detection", detection);
            telemetry.addData("Next", nextRoute);
        });

        telemetry.addData("Plan", ROUTE_A + " -> left/center/right/park/safe");
        telemetry.addData("Status", "initialized; waiting for start");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        try {
            // 3) One call = one stored route, driven to completion (commands included).
            routes.run(ROUTE_A);

            // 4) Decide between any number of candidates with one ordered table.
            detection = detect();
            RouteSelector.Choice choice = RouteSelector.create()
                    .when("detected LEFT", () -> detection == Detection.LEFT, ROUTE_LEFT)
                    .when("detected CENTER", () -> detection == Detection.CENTER, ROUTE_CENTER)
                    .when("detected RIGHT", () -> detection == Detection.RIGHT, ROUTE_RIGHT)
                    .when("not enough time left", () -> getRuntime() > 24.0, ROUTE_PARK)
                    .otherwise(ROUTE_SAFE)       // explicit fallback, required by design
                    .choose();

            nextRoute = choice.label + " -> " + choice.routeName;
            telemetry.addData("Decision", nextRoute);
            telemetry.update();

            // 5) The runner re-anchors this route at the robot's actual pose, so all six
            //    JSON files stay independent of each other.
            routes.run(choice.routeName);
        } catch (RouteRunner.RouteFailure e) {
            // 6) Failure is explicit; abort instead of guessing another path.
            telemetry.addData("Aborted", e.getMessage());
            telemetry.update();
            requestOpModeStop();
        } finally {
            // 7) Always close: stops the drivetrain and publishes final pose/NOT_READY.
            if (routes != null) routes.close();
        }
    }

    /**
     * Swap this for the real detector (vision, sensor, gamepad selection, ...). It runs once,
     * after route A, so the table above always reads a fresh value.
     */
    private Detection detect() {
        // TODO: return vision.sleeve() == Sleeve.LEFT ? Detection.LEFT : ...;
        return Detection.NONE;
    }

    private boolean verifyRoutes() {
        boolean missing = false;
        for (String name : REQUIRED_ROUTES) {
            if (RobotNetworkService.get().routes.get(name) == null) {
                telemetry.addData("Missing route", name);
                missing = true;
            }
        }
        if (!missing) return true;
        telemetry.addLine("Save these routes, then re-initialize");
        telemetry.update();
        requestOpModeStop();
        return false;
    }
}
