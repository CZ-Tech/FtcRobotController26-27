package org.firstinspires.ftc.teamcode.common.command.auto;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Ordered, declarative route choice for imperative OpModes.
 *
 * <p>Instead of nesting {@code if}/{@code else} per branch, list the candidates once in
 * priority order and let the first matching condition win. Adding a fourth or fifth branch
 * is one more line and the fallback stays explicit:</p>
 *
 * <pre>
 * RouteSelector.Choice next = RouteSelector.create()
 *         .when("sleeve left",    () -&gt; sleeve == Sleeve.LEFT,   "B-left")
 *         .when("sleeve center",  () -&gt; sleeve == Sleeve.CENTER, "B-center")
 *         .when("sleeve right",   () -&gt; sleeve == Sleeve.RIGHT,  "B-right")
 *         .when("out of time",    () -&gt; getRuntime() &gt; 24.0,     "B-park")
 *         .otherwise("B-safe")
 *         .choose();
 * routes.run(next.routeName);
 * </pre>
 *
 * <p>Conditions are evaluated lazily in declaration order and stop at the first match, so an
 * expensive vision query in a later rule is never run once an earlier rule decided. A selector
 * with no matching rule and no {@code otherwise} is an error, never a silent default.</p>
 *
 * <p>For a decision that is exactly one discrete value with every case listed, a
 * {@code Map<Enum, String>} lookup is an equally good alternative; this class also covers
 * heterogeneous rules (time, pose, gamepad, detection) in one priority list.</p>
 */
public final class RouteSelector {
    /** The winning rule: which route to run and why. */
    public static final class Choice {
        public final String routeName;
        /** Label of the rule that matched, useful as a telemetry/Logcat reason. */
        public final String label;

        private Choice(String routeName, String label) {
            this.routeName = routeName;
            this.label = label;
        }

        @Override
        public String toString() {
            return routeName + " (" + label + ")";
        }
    }

    private static final class Rule {
        final String label;
        /** Null only for the fallback rule. */
        final BooleanSupplier condition;
        final String routeName;

        Rule(String label, BooleanSupplier condition, String routeName) {
            this.label = label;
            this.condition = condition;
            this.routeName = routeName;
        }
    }

    private final List<Rule> rules = new ArrayList<>();
    private boolean fallbackUsed;

    private RouteSelector() {}

    public static RouteSelector create() {
        return new RouteSelector();
    }

    /** Add a guarded candidate; rules are tried in the order they are added. */
    public RouteSelector when(String label, BooleanSupplier condition, String routeName) {
        return add(label, condition, routeName, false);
    }

    /** Same as above with the route name as its own label. */
    public RouteSelector when(BooleanSupplier condition, String routeName) {
        return add(routeName, condition, routeName, false);
    }

    /** Unconditional last resort; only one allowed and nothing may follow it. */
    public RouteSelector otherwise(String routeName) {
        return add("otherwise", null, routeName, true);
    }

    /** First matching rule, in declaration order. */
    public Choice choose() {
        if (rules.isEmpty()) {
            throw new IllegalStateException("no route rules; add when(...) and otherwise(...)");
        }
        for (Rule rule : rules) {
            if (rule.condition == null || rule.condition.getAsBoolean()) {
                return new Choice(rule.routeName, rule.label);
            }
        }
        throw new IllegalStateException("no route rule matched; add otherwise(...)");
    }

    /** Convenience for callers that do not need the matched label. */
    public String select() {
        return choose().routeName;
    }

    private RouteSelector add(String label, BooleanSupplier condition,
                              String routeName, boolean fallback) {
        if (fallbackUsed) {
            throw new IllegalStateException(
                    "a rule was added after otherwise(); otherwise must stay last");
        }
        if (!fallback && condition == null) {
            throw new IllegalArgumentException("condition == null");
        }
        if (routeName == null || routeName.trim().isEmpty()) {
            throw new IllegalArgumentException("routeName is empty");
        }
        if (label == null || label.trim().isEmpty()) {
            throw new IllegalArgumentException("label is empty");
        }
        rules.add(new Rule(label, condition, routeName));
        if (fallback) fallbackUsed = true;
        return this;
    }
}
