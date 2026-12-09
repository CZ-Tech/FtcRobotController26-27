package org.firstinspires.ftc.teamcode.common.command.auto.plan;

import java.util.Collection;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Immutable branching graph over stored AzConductor routes.
 *
 * <p>One node is one stored route (a name in {@code RouteStore}); its branches are
 * evaluated in declaration order after that route completes and the first passing guard
 * becomes the next node. A node without branches ends the plan. The graph is pure data:
 * it never touches hardware, storage or the network, so a preview tool can inspect it
 * without a robot.</p>
 *
 * <pre>
 * RoutePlan plan = RoutePlan.builder("A")
 *         .name("score")
 *         .node("A", "route-A")
 *             .when("sleeve is blue", ctx -&gt; sleeveIsBlue(), "B1")
 *             .otherwise("B2")
 *         .node("B1", "route-B1")
 *         .node("B2", "route-B2")
 *         .build();
 * </pre>
 */
public final class RoutePlan {
    /** One outgoing edge: guard, human-readable label and target node id. */
    public static final class Branch {
        public final String label;
        public final BranchCondition condition;
        public final String targetId;
        /** True for {@code otherwise}, i.e. an unconditional last edge. */
        public final boolean fallback;

        private Branch(String label, BranchCondition condition, String targetId, boolean fallback) {
            this.label = label;
            this.condition = condition;
            this.targetId = targetId;
            this.fallback = fallback;
        }

        @Override
        public String toString() {
            return "Branch{" + label + " -> " + targetId + (fallback ? ", fallback" : "") + "}";
        }
    }

    /** One stored route plus its outgoing edges. */
    public static final class Node {
        public final String id;
        public final String routeName;
        public final List<Branch> branches;

        private Node(String id, String routeName, List<Branch> branches) {
            this.id = id;
            this.routeName = routeName;
            this.branches = branches;
        }

        /** A terminal node ends the plan after its route completes. */
        public boolean terminal() {
            return branches.isEmpty();
        }

        @Override
        public String toString() {
            return "Node{" + id + " -> route '" + routeName + "', branches=" + branches.size() + "}";
        }
    }

    private final String name;
    private final String startId;
    private final Map<String, Node> nodes;
    private final int maxNodes;

    private RoutePlan(String name, String startId, Map<String, Node> nodes, int maxNodes) {
        this.name = name;
        this.startId = startId;
        this.nodes = Collections.unmodifiableMap(nodes);
        this.maxNodes = maxNodes;
    }

    public String name() {
        return name;
    }

    public String startId() {
        return startId;
    }

    public Node start() {
        return node(startId);
    }

    public Node node(String id) {
        Node node = nodes.get(id);
        if (node == null) throw new IllegalArgumentException("unknown plan node '" + id + "'");
        return node;
    }

    /** Nodes in declaration order. */
    public Collection<Node> nodes() {
        return nodes.values();
    }

    public int size() {
        return nodes.size();
    }

    /** Every distinct stored route referenced by the plan, in declaration order. */
    public Set<String> routeNames() {
        Set<String> names = new LinkedHashSet<>();
        for (Node node : nodes.values()) names.add(node.routeName);
        return Collections.unmodifiableSet(names);
    }

    /** Runtime guard against an accidental cycle: no plan may execute more nodes than this. */
    public int maxNodes() {
        return maxNodes;
    }

    /**
     * First branch of {@code nodeId} whose condition passes; null when none does.
     *
     * <p>Conditions run in declaration order on the OpMode control thread. A throwing
     * condition propagates to the caller, which aborts the plan instead of guessing.</p>
     */
    public Branch select(String nodeId, BranchContext context) {
        for (Branch branch : node(nodeId).branches) {
            if (branch.condition.test(context)) return branch;
        }
        return null;
    }

    public static Builder builder(String startId) {
        return new Builder(startId);
    }

    /** Fluent, validating plan builder. */
    public static final class Builder {
        private static final int DEFAULT_MAX_NODES = 32;

        private final String startId;
        private String name = "branched";
        private int maxNodes = DEFAULT_MAX_NODES;
        private final Map<String, NodeBuilder> nodes = new LinkedHashMap<>();

        private Builder(String startId) {
            this.startId = requireText(startId, "startId");
        }

        public Builder name(String name) {
            this.name = requireText(name, "name");
            return this;
        }

        /** Cap executed nodes; guards against an accidental cycle. Defaults to 32. */
        public Builder maxNodes(int maxNodes) {
            if (maxNodes < 1) throw new IllegalArgumentException("maxNodes must be positive");
            this.maxNodes = maxNodes;
            return this;
        }

        public NodeBuilder node(String id, String routeName) {
            requireText(id, "node id");
            requireText(routeName, "routeName of node '" + id + "'");
            if (nodes.containsKey(id)) {
                throw new IllegalArgumentException("duplicate node id '" + id + "'");
            }
            NodeBuilder builder = new NodeBuilder(id, routeName);
            nodes.put(id, builder);
            return builder;
        }

        public RoutePlan build() {
            if (nodes.isEmpty()) throw new IllegalArgumentException("plan has no nodes");
            if (!nodes.containsKey(startId)) {
                throw new IllegalArgumentException("start node '" + startId + "' is not defined");
            }
            Map<String, Node> built = new LinkedHashMap<>();
            for (NodeBuilder builder : nodes.values()) built.put(builder.id, builder.toNode());
            for (Node node : built.values()) {
                for (Branch branch : node.branches) {
                    if (!built.containsKey(branch.targetId)) {
                        throw new IllegalArgumentException("node '" + node.id
                                + "' branches to undefined node '" + branch.targetId + "'");
                    }
                }
            }
            return new RoutePlan(name, startId, built, maxNodes);
        }

        /** One node under construction. All methods return this builder for chaining. */
        public final class NodeBuilder {
            private final String id;
            private final String routeName;
            private final List<Branch> branches = new java.util.ArrayList<>();
            private boolean fallbackUsed;

            private NodeBuilder(String id, String routeName) {
                this.id = id;
                this.routeName = routeName;
            }

            /** Add a guarded edge; edges are evaluated in the order they are declared. */
            public NodeBuilder when(String label, BranchCondition condition, String targetId) {
                return branch(label, condition, targetId, false);
            }

            /** Add the unconditional fallback edge; only one is allowed and it must be last. */
            public NodeBuilder otherwise(String targetId) {
                return branch("otherwise", BranchCondition.ALWAYS, targetId, true);
            }

            private NodeBuilder branch(String label, BranchCondition condition,
                                       String targetId, boolean fallback) {
                if (fallbackUsed) {
                    throw new IllegalArgumentException("node '" + id
                            + "' already has an otherwise branch");
                }
                requireText(label, "branch label of node '" + id + "'");
                requireText(targetId, "branch target of node '" + id + "'");
                if (condition == null) {
                    throw new IllegalArgumentException("branch '" + label
                            + "' of node '" + id + "' has no condition");
                }
                branches.add(new Branch(label, condition, targetId, fallback));
                if (fallback) fallbackUsed = true;
                return this;
            }

            public NodeBuilder node(String id, String routeName) {
                return Builder.this.node(id, routeName);
            }

            public RoutePlan build() {
                return Builder.this.build();
            }

            private Node toNode() {
                return new Node(id, routeName,
                        Collections.unmodifiableList(new java.util.ArrayList<>(branches)));
            }
        }
    }

    private static String requireText(String value, String what) {
        if (value == null || value.trim().isEmpty()) {
            throw new IllegalArgumentException(what + " must be a non-empty string");
        }
        return value;
    }
}
