package org.firstinspires.ftc.teamcode.opmode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.subsystem.Shooter;

/**
 * 只初始化 {@link Shooter}，用摇杆维护一个虚拟的机器人位姿，测试蓝方时 turnner 的自动瞄准。
 *
 * <p>左摇杆 X/Y 控制虚拟机器人在场地坐标系中的 X/Y 位置，右摇杆 X 控制虚拟机器人的朝向。
 * 初始位姿为场地原点，朝向场地 Y 轴正方向（90°）。</p>
 */
@TeleOp(name = "Shooter Turnner Test BLUE", group = "Test")
public class ShooterTurnnerTestBlue extends LinearOpMode {
    /** autoAim 使用的联盟颜色。 */
    private static final String ALLIANCE_COLOR = "BLUE";
    /** 摇杆满偏时虚拟机器人的移动速度（英寸/秒）。 */
    private static final double MOVE_SPEED_IN_PER_SEC = 30.0;
    /** 摇杆满偏时虚拟机器人的旋转速度（度/秒）。 */
    private static final double TURN_SPEED_DEG_PER_SEC = 90.0;
    private static final double STICK_DEADBAND = 0.05;

    private static final double INITIAL_X_IN = 0.0;
    private static final double INITIAL_Y_IN = 0.0;
    /** 场地坐标系中 0° 指向 +X，90° 指向 +Y。 */
    private static final double INITIAL_HEADING_DEG = 90.0;

    @Override
    public void runOpMode() throws InterruptedException {
        double virtualX = INITIAL_X_IN;
        double virtualY = INITIAL_Y_IN;
        double virtualHeadingDeg = INITIAL_HEADING_DEG;

        // Shooter 的构造与 autoAim 需要 Robot 上的 hardwareMap / telemetry，
        // 这里只准备这些字段，不调用 Robot.init()，因此不会初始化其他子系统。
        Robot robot = new Robot();
        robot.hardwareMap = hardwareMap;
        robot.telemetry = telemetry;
        robot.opMode = this;

        Shooter shooter = new Shooter(robot);
        try {
            telemetry.addLine("Shooter turnner test ready (BLUE)");
            telemetry.addLine("Left stick: move virtual robot (field X/Y)");
            telemetry.addLine("Right stick X: rotate virtual robot heading");
            telemetry.addData("Alliance", ALLIANCE_COLOR);
            telemetry.update();

            waitForStart();

            long lastUpdateNs = System.nanoTime();
            while (opModeIsActive()) {
                long nowNs = System.nanoTime();
                double dtSec = Math.min((nowNs - lastUpdateNs) / 1_000_000_000.0, 0.1);
                lastUpdateNs = nowNs;

                double forward = deadband(-gamepad1.left_stick_y);
                double strafe = deadband(gamepad1.left_stick_x);
                double turn = deadband(gamepad1.right_stick_x);

                virtualX += strafe * MOVE_SPEED_IN_PER_SEC * dtSec;
                virtualY += forward * MOVE_SPEED_IN_PER_SEC * dtSec;
                // 右摇杆向右为正（顺时针），场地朝向角逆时针为正。
                virtualHeadingDeg = normalizeDegrees(
                        virtualHeadingDeg - turn * TURN_SPEED_DEG_PER_SEC * dtSec);

                Pose2D virtualPose = new Pose2D(
                        DistanceUnit.INCH,
                        virtualX,
                        virtualY,
                        AngleUnit.DEGREES,
                        virtualHeadingDeg);
                shooter.autoAim(virtualPose, ALLIANCE_COLOR);

                telemetry.addData("Virtual X (in)", "%.2f", virtualX);
                telemetry.addData("Virtual Y (in)", "%.2f", virtualY);
                telemetry.addData("Virtual Heading (deg)", "%.1f", virtualHeadingDeg);
                telemetry.addData("Alliance", ALLIANCE_COLOR);
                telemetry.addData("Turnner Position", "%.4f", shooter.turnnerPosition);
                telemetry.update();

                idle();
            }
        } finally {
            shooter.Reset();
            shooter.onShutdown();
        }
    }

    private static double deadband(double value) {
        return Math.abs(value) < STICK_DEADBAND ? 0.0 : value;
    }

    private static double normalizeDegrees(double degrees) {
        degrees %= 360.0;
        if (degrees > 180.0) degrees -= 360.0;
        if (degrees <= -180.0) degrees += 360.0;
        return degrees;
    }
}
