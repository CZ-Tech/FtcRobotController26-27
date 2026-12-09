package org.firstinspires.ftc.teamcode.common.command.auto.plan;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.common.network.RouteJson;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/**
 * Field-geometry helpers for one stored route body.
 *
 * <p>{@link org.firstinspires.ftc.teamcode.common.command.auto.SplineTracker#begin} makes
 * the first geometric frame of a route the reference pose of the whole run: it rebases the
 * field transform so the robot currently reads exactly that frame. Therefore, when several
 * stored routes are chained, the next route's anchor must become the robot's
 * <em>actual</em> pose; a mismatched anchor silently translates and rotates every later
 * waypoint of that route.</p>
 *
 * <p>{@link #reanchor} rewrites only the first geometric frame's x/y/heading and keeps
 * every other frame, every tangent and every command untouched. The route's absolute field
 * geometry is preserved, so independently authored routes compose without any head-to-tail
 * requirement on the JSON files.</p>
 */
public final class RouteGeometry {
    /** One geometric frame, in field inches/degrees. */
    public static final class Point {
        public final double xIn;
        public final double yIn;
        public final double headingDeg;

        public Point(double xIn, double yIn, double headingDeg) {
            this.xIn = xIn;
            this.yIn = yIn;
            this.headingDeg = headingDeg;
        }

        @Override
        public String toString() {
            return String.format(java.util.Locale.ROOT, "(%.2f, %.2f, %.1f)",
                    xIn, yIn, headingDeg);
        }
    }

    private RouteGeometry() {}

    /** First frame carrying x/y, or null for a route made only of wait frames. */
    public static Point firstPoint(String json) throws JSONException {
        return endpoint(json, true);
    }

    /** Last frame carrying x/y, or null for a route made only of wait frames. */
    public static Point lastPoint(String json) throws JSONException {
        return endpoint(json, false);
    }

    /**
     * Move the route's first geometric frame onto {@code pose}, keeping everything else.
     *
     * <p>Use this for every node after the first one. The first node must keep its authored
     * anchor: that is what establishes the field frame for the whole plan.</p>
     *
     * @return the rewritten version 2 route body, or the input unchanged when it has no
     *         geometric frame
     */
    public static String reanchor(String json, Pose2D pose) throws JSONException {
        if (json == null) return null;
        if (pose == null) throw new IllegalArgumentException("pose == null");

        JSONArray frames = RouteJson.frames(json);
        for (int i = 0; i < frames.length(); i++) {
            JSONObject frame = frames.optJSONObject(i);
            if (!isGeometric(frame)) continue;
            frame.put("x", pose.getX(DistanceUnit.INCH));
            frame.put("y", pose.getY(DistanceUnit.INCH));
            frame.put("heading", pose.getHeading(AngleUnit.DEGREES));
            return new JSONObject()
                    .put("version", RouteJson.CURRENT_VERSION)
                    .put("frames", frames)
                    .toString();
        }
        return json;
    }

    /** Straight-line distance between two stored endpoints, inches. */
    public static double positionError(Point a, Point b) {
        if (a == null || b == null) return Double.NaN;
        return Math.hypot(a.xIn - b.xIn, a.yIn - b.yIn);
    }

    /** Absolute wrapped heading difference between two stored endpoints, degrees. */
    public static double headingErrorDeg(Point a, Point b) {
        if (a == null || b == null) return Double.NaN;
        return Math.abs(BranchCondition.wrapDegrees(a.headingDeg - b.headingDeg));
    }

    private static Point endpoint(String json, boolean first) throws JSONException {
        JSONArray frames = RouteJson.frames(json);
        for (int step = 0; step < frames.length(); step++) {
            int index = first ? step : frames.length() - 1 - step;
            JSONObject frame = frames.optJSONObject(index);
            if (!isGeometric(frame)) continue;
            return new Point(frame.getDouble("x"), frame.getDouble("y"),
                    frame.optDouble("heading", 0));
        }
        return null;
    }

    private static boolean isGeometric(JSONObject frame) {
        return frame != null && !frame.has("wait") && frame.has("x") && frame.has("y");
    }
}
