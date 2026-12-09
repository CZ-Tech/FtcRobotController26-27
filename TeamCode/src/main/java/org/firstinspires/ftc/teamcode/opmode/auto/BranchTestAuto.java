package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.common.command.auto.RouteRunner;
import org.firstinspires.ftc.teamcode.common.network.RobotNetworkService;
import org.firstinspires.ftc.teamcode.common.network.RouteRepository;
import org.firstinspires.ftc.teamcode.common.opmode.RobotLinearOpMode;

/**
 * On-robot branch test: run stored route {@code A}, then {@code B1} or {@code B2} according
 * to a plain static variable. No gamepad input is involved, so it is a pure autonomous run.
 *
 * <h2>How to use</h2>
 * <ol>
 *     <li>Save three routes named exactly {@code A}, {@code B1}, {@code B2} and place the
 *     robot on A's starting pose.</li>
 *     <li>Set {@link #BRANCH} to {@code 0} (continue to {@code B1}) or {@code 1} (continue
 *     to {@code B2}), then build and deploy. Any other value aborts in INIT.</li>
 *     <li>Select {@code Branch Test} on the Driver Station, INIT, START.</li>
 * </ol>
 *
 * <h2>What it checks</h2>
 * <ul>
 *     <li>A ends and its commands finish, then the selected route starts without an odometry
 *     jump: the runner re-anchors B at the robot's actual pose, so B1/B2 do not have to share
 *     A's endpoint in the JSON.</li>
 *     <li>The junction necessarily pauses the drivetrain for a moment; that is expected.</li>
 *     <li>Missing routes or any execution failure abort the OpMode with a telemetry message
 *     instead of silently continuing.</li>
 * </ul>
 */
@Autonomous(name = "Branch Test", group = "AzConductor")
public class BranchTestAuto extends RobotLinearOpMode {
    /** Must match the names saved in the route list exactly. */
    private static final String ROUTE_A = "A";
    private static final String ROUTE_B1 = "B1";
    private static final String ROUTE_B2 = "B2";

    /**
     * Which branch to take after A: {@code 0} = B1, {@code 1} = B2.
     *
     * <p>Change this value, rebuild and deploy to test the other side. Nothing else needs to
     * change, and no driver input is read during the run.</p>
     */
    private static int BRANCH = 0;

    private RouteRunner routes;

    @Override
    protected void runRobotOpMode() throws InterruptedException {
        if (BRANCH != 0 && BRANCH != 1) {
            telemetry.addData("Error", "BRANCH must be 0 (B1) or 1 (B2), got " + BRANCH);
            telemetry.update();
            requestOpModeStop();
            return;
        }
        if (!requireRoutes(ROUTE_A, ROUTE_B1, ROUTE_B2)) return;

        // INIT: the runner resets odometry, so it must be created before waitForStart().
        routes = RouteRunner.create(robot);
        routes.extraTelemetry(() -> telemetry.addData("Branch",
                BRANCH == 0 ? "0 -> " + ROUTE_B1 : "1 -> " + ROUTE_B2));

        telemetry.addData("Test", ROUTE_A + " -> " + (BRANCH == 0 ? ROUTE_B1 : ROUTE_B2));
        telemetry.addData("Routes", ROUTE_A + ", " + ROUTE_B1 + ", " + ROUTE_B2);
        telemetry.addData("Status", "initialized; waiting for start");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) {
            routes.close();
            return;
        }

        try {
            // 1) Common first segment: blocks until the path and its commands are done.
            routes.run(ROUTE_A);

            // 2) Plain variable decides the second segment.
            String nextRoute = BRANCH == 0 ? ROUTE_B1 : ROUTE_B2;
            telemetry.addData("Next route", nextRoute);
            telemetry.update();

            // 3) Second segment, re-anchored at the actual pose by the runner.
            routes.run(nextRoute);
        } catch (RouteRunner.RouteFailure e) {
            telemetry.addData("Aborted", e.getMessage());
            telemetry.update();
            requestOpModeStop();
        } finally {
            routes.close();
        }
    }

    /** Fail in INIT, not mid-match: report every missing name and what is actually stored. */
    private boolean requireRoutes(String... names) {
        boolean ok = true;
        for (String name : names) {
            if (RobotNetworkService.get().routes.get(name) == null) {
                telemetry.addData("Missing route", name);
                ok = false;
            }
        }
        if (ok) return true;

        StringBuilder stored = new StringBuilder();
        for (RouteRepository.Entry entry : RobotNetworkService.get().routes.list()) {
            if (stored.length() > 0) stored.append(", ");
            stored.append(entry.name);
        }
        telemetry.addData("Available", stored.length() == 0 ? "(none)" : stored.toString());
        telemetry.addLine("Save the routes above, then re-initialize");
        telemetry.update();
        requestOpModeStop();
        return false;
    }
}
