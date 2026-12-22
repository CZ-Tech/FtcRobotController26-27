package org.firstinspires.ftc.teamcode.opmode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.subsystem.Shooter;

/**
 * 只初始化 {@link Shooter}，用摇杆维护一个虚拟的机器人位姿，测试红方时 turnner 的自动瞄准。
 *
 * <p>左摇杆 X/Y 控制虚拟机器人在场地坐标系中的 X/Y 位置，右摇杆 X 控制虚拟机器人的朝向。
 * 初始位姿为场地原点，朝向场地 Y 轴正方向（90°）。</p>
 */
@TeleOp(name = "Shooter Turnner Test RED", group = "Test")
public class ShooterTurnnerTestRed extends LinearOpMode {
    /** autoAim 使用的联盟颜色。 */
    private static final String ALLIANCE_COLOR = "RED";
    /** 摇杆满偏时虚拟机器人的移动速度（英寸/秒）。 */
    private static final double MOVE_SPEED_IN_PER_SEC = 30.0;
    /** 摇杆满偏时虚拟机器人的旋转速度（度/秒）。 */
    private static final double TURN_SPEED_DEG_PER_SEC = 90.0;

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
            telemetry.addLine("Shooter turnner test ready (RED)");
            telemetry.addLine("Left stick: move virtual robot (field X/Y)");
            telemetry.addLine("Right stick X: rotate virtual robot heading");
            telemetry.addLine("Hold Cross: turnner position 0");
            telemetry.addData("Alliance", ALLIANCE_COLOR);
            telemetry.update();

            shooter.Reset();
            waitForStart();

            long lastUpdateNs = System.nanoTime();
            while (opModeIsActive()) {
                // 与 Solo 相同：autoAim 使用本轮开始时的虚拟位姿。
                Pose2D virtualPose = new Pose2D(
                        DistanceUnit.INCH,
                        virtualX,
                        virtualY,
                        AngleUnit.DEGREES,
                        virtualHeadingDeg);
                handleCrossZero(shooter, virtualPose);

                long nowNs = System.nanoTime();
                double dtSec = (nowNs - lastUpdateNs) / 1_000_000_000.0;
                lastUpdateNs = nowNs;

                // 与 Solo 相同的摇杆读取方式（不做死区/曲线处理）。
                double axial = -gamepad1.left_stick_y;
                double lateral = gamepad1.left_stick_x;
                double yaw = gamepad1.right_stick_x;

                // 与 OdoDrivetrain.driveRobot 相同的归一化：三轴叠加超过 1 时同比例缩小。
                double denominator = Math.max(
                        Math.abs(axial) + Math.abs(lateral) + Math.abs(yaw), 1.0);
                double forwardPower = axial / denominator;
                double strafePower = lateral / denominator;
                double yawPower = yaw / denominator;

                virtualX += strafePower * MOVE_SPEED_IN_PER_SEC * dtSec;
                virtualY += forwardPower * MOVE_SPEED_IN_PER_SEC * dtSec;
                // Solo 的正 yaw 对应顺时针旋转；场地朝向角逆时针为正。
                virtualHeadingDeg = normalizeDegrees(
                        virtualHeadingDeg - yawPower * TURN_SPEED_DEG_PER_SEC * dtSec);

                telemetry.addData("Virtual X (in)", "%.2f", virtualX);
                telemetry.addData("Virtual Y (in)", "%.2f", virtualY);
                telemetry.addData("Virtual Heading (deg)", "%.1f", virtualHeadingDeg);
                telemetry.addData("Alliance", ALLIANCE_COLOR);
                telemetry.addData("Turnner Position", "%.4f", shooter.turnnerPosition);
                telemetry.update();

                shooter.manualTurnner(gamepad1);

                idle();

            }


        } finally {
            shooter.Reset();
            shooter.onShutdown();
        }
    }

    /**
     * 按住 cross 键时把 turnner 舵机的归一化位置设置为 0 并暂停自动瞄准，
     * 松开后恢复正常自动瞄准。
     */
    private void handleCrossZero(Shooter shooter, Pose2D virtualPose) {
        if (gamepad1.cross) {
            shooter.setTurnnerPosition(0.0);
        } else {
            shooter.autoAim(virtualPose, ALLIANCE_COLOR);
        }
    }

    private static double normalizeDegrees(double degrees) {
        degrees %= 360.0;
        if (degrees > 180.0) degrees -= 360.0;
        if (degrees <= -180.0) degrees += 360.0;
        return degrees;
    }
}
