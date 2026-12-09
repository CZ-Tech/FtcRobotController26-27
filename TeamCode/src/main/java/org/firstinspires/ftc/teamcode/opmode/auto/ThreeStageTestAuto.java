package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.common.command.auto.plan.RoutePlan;

/**
 * 三段分支的实机测试模板：A 之后二选一，选出的那一段之后再二选一。
 *
 * <p>它用来验证“多层分支”这条链路本身：两层选择都由下面的静态变量决定，
 * 不需要视觉、传感器或手柄，改数字后重新构建部署即可测任意组合。</p>
 *
 * <pre>
 * A ──STAGE1=0──> B1 ──STAGE2=0──> C1
 *   │                └──STAGE2=1──> C2
 *   └──STAGE1=1──> B2 ──STAGE2=0──> C1
 *                     └──STAGE2=1──> C2
 * </pre>
 *
 * <p>五条路线（A、B1、B2、C1、C2）都必须是机器人路线列表里已保存的名字；
 * 缺任意一条时 INIT 会显示缺失项并拒绝启动。C1/C2 没有出边，所以跑到它们之后
 * 整条计划就结束了。</p>
 */
@Autonomous(name = "Three Stage Test", group = "AzConductor")
public class ThreeStageTestAuto extends MultiBranchedOpmode {
    /** 第一层分支：0 → B1，1 → B2。 */
    private static int STAGE1 = 0;
    /** 第二层分支：0 → C1，1 → C2（从 B1 还是 B2 进来都适用）。 */
    private static int STAGE2 = 0;

    @Override
    protected RoutePlan buildPlan() {
        // 静态变量写错时在 INIT 就失败，不会等到比赛中跑一半才出问题。
        if (!valid(STAGE1) || !valid(STAGE2)) {
            throw new IllegalArgumentException(
                    "STAGE1/STAGE2 只能是 0 或 1，当前为 " + STAGE1 + "/" + STAGE2);
        }
        telemetry.addData("STAGE1", STAGE1 + " -> " + (STAGE1 == 0 ? "B1" : "B2"));
        telemetry.addData("STAGE2", STAGE2 + " -> " + (STAGE2 == 0 ? "C1" : "C2"));

        return RoutePlan.builder("A")
                .name("three-stage")
                // 第一层：A 的路径和它的命令都结束后，才按声明顺序求值这些条件。
                .node("A", "A")
                    .when("STAGE1 = 0", ctx -> STAGE1 == 0, "B1")
                    .otherwise("B2")
                // 第二层：从 B1 进来时再选一次，条件可用这段时间里积累的状态。
                .node("B1", "B1")
                    .when("STAGE2 = 0", ctx -> STAGE2 == 0, "C1")
                    .otherwise("C2")
                // 第二层的另一个入口：B2 之后复用同一组 C1/C2。
                .node("B2", "B2")
                    .when("STAGE2 = 0", ctx -> STAGE2 == 0, "C1")
                    .otherwise("C2")
                // 没有出边的节点就是终点，跑到这里计划结束。
                .node("C1", "C1")
                .node("C2", "C2")
                .build();
    }

    /** 静态变量只允许 0/1，其余值视为配置错误。 */
    private static boolean valid(int stage) {
        return stage == 0 || stage == 1;
    }
}
