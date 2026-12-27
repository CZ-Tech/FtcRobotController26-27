package org.firstinspires.ftc.teamcode.opmode.teleop;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.common.drive.MixedOdo;
import org.firstinspires.ftc.teamcode.common.drive.OdoDrivetrain;
import org.firstinspires.ftc.teamcode.common.opmode.RobotLinearOpMode;
import org.firstinspires.ftc.teamcode.common.subsystem.Puller;
import org.firstinspires.ftc.teamcode.common.subsystem.Shooter;

/**
 * Minimal field-centric drivetrain test.
 *
 * <p>Only initializes MixedOdo and OdoDrivetrain. Vision, subsystems, commands,
 * and the rest of Robot.init() are intention   ally not initialized.</p>
 */
@TeleOp(name = "Solo", group = "TeleOp")
public class Solo extends RobotLinearOpMode {
    private static final double WHEEL_TEST_POWER = 0.25;
    private static final double SHOOTER_POWER_ADJUST_RATE = 0.1; // 每秒调节量

    protected Alliance allianceColor = Alliance.BLUE;
    private boolean ShooterOn = false;
    private boolean crossReverseActive = false;
    private double shooterPower = Shooter.SHOOT_POWER;
    private long lastLoopNs = 0;
    /** LT 按下后到 transfer 接球的延时。 */
    private static final long SHOOT_TRANSFER_DELAY_MS = 800L;
    /** 松开 LT 后等待这个延时线程退出的上限，超时就不再等它。 */
    private static final long SHOOT_THREAD_JOIN_TIMEOUT_MS = 100L;

    /** LT 按下时手动创建的延时线程；同一时刻只保留一个，松开时手动回收。 */
    private Thread shootThread = null;

    @TeleOp(name = "Solo🔴RED", group = "TeleOp")
    public static class SoloRED extends Solo{
        @Override
        public void runRobotOpMode(){
            allianceColor = Alliance.RED;
            super.runRobotOpMode();
        }
    }

    @TeleOp(name = "Solo🔵BLUE", group = "TeleOp")
    public static class SoloBLUE extends Solo{
        @Override
        public void runRobotOpMode(){
            allianceColor = Alliance.BLUE;
            super.runRobotOpMode();
        }
    }

    @Override
    protected void runRobotOpMode() {
        robot.opMode = this;
        robot.hardwareMap = hardwareMap;
        robot.telemetry = telemetry;

        try {
            robot.odo = new MixedOdo(robot, false);
            robot.odoDrivetrain = new OdoDrivetrain(robot);

            telemetry.addLine("Headless Drive ready");
            telemetry.addLine("Left stick: field translation");
            telemetry.addLine("Right stick X: turn");
            telemetry.addLine("Wheel test: LB=forward, RB=reverse");
            telemetry.addLine("X=LF  Y=RF  A=LB  B=RB");
            telemetry.update();

            //robot.odo.resetPosAndIMU();


            waitForStart();
            lastLoopNs = System.nanoTime();
            //shooter保持开启

            runWhileActive(() -> {
                //↓上层部分///////////////////////////////////////////////////////////////////////////
                //robot.subsystem.shooter.autoAim(allianceColor.toString()); //自动保持瞄准
                /*
                    键位表
                    键位 │ 左右摇杆 │    左Bumper    │   左Trigger   │    Triangle    │      Cross       │     右Bumper     │  右Trigger  │   dpad up&down   │ Options+Share
                    ────┼─────────┼───────────────┼───────────────┼────────────────┼──────────────────┼─────────────────┼─────────────┼──────────────────┼──────────────
                    指令 │ 移动机器 │ 开关shooter预热 │ 发射(shoot()) │ 按住手动transfer │  按住上层全速反转   │puller store/down│  按住intaker │ 调发射功率(±0.1/s) │  重置车头朝向
                 */
                long nowNs = System.nanoTime();
                double dtSec = (nowNs - lastLoopNs) / 1_000_000_000.0;
                lastLoopNs = nowNs;

                if ((gamepad1.options && gamepad1.shareWasPressed()) || (gamepad1.optionsWasPressed() && gamepad1.share)){
                    robot.odoDrivetrain.resetYaw();
                }

                //Puller控制-------------------------------------------------------------------------
                if (gamepad1.rightBumperWasPressed()) {
                    if (robot.subsystem.puller.getPullerState() == Puller.STATE_DOWN) {
                        robot.subsystem.puller.store();
                    } else {
                        robot.subsystem.puller.down();
                    }
                }

                //先统一采样边沿按键，避免按住Cross期间遗留旧边沿事件----------------------------------------
                boolean rightTriggerPressed = gamepad1.rightTriggerWasPressed();
                boolean rightTriggerReleased = gamepad1.rightTriggerWasReleased();
                boolean leftBumperPressed = gamepad1.leftBumperWasPressed();
                boolean leftTriggerPressed = gamepad1.leftTriggerWasPressed();
                boolean leftTriggerReleased = gamepad1.leftTriggerWasReleased();
                boolean trianglePressed = gamepad1.triangleWasPressed();
                boolean triangleReleased = gamepad1.triangleWasReleased();

                //通过dpad up/down调节发射功率（每秒±0.1）-----------------------------------------------
                double prevShooterPower = shooterPower;
                if (gamepad1.dpad_up && !gamepad1.dpad_down) {
                    Shooter.SHOOT_POWER = Range.clip(shooterPower + SHOOTER_POWER_ADJUST_RATE * dtSec, 0.0, 1.0);

                } else if (gamepad1.dpad_down && !gamepad1.dpad_up) {
                    Shooter.SHOOT_POWER = Range.clip(shooterPower - SHOOTER_POWER_ADJUST_RATE * dtSec, 0.0, 1.0);

                }

                //左右 dpad 手动微调炮台（仿照 Shooter.manualTurnner，仅把 up/down 换成 left/right）--------
                manualTurnner(gamepad1);

                //按住Cross：所有上层电机（intaker、transfer、shooter）全速反转，松开停止
                if (gamepad1.cross) {
                    //反转部分
                    ShooterOn = false;
                    robot.subsystem.commands.stopAutoShoot();
                    if (!crossReverseActive) {
                        robot.subsystem.intaker.setIntakePower(-1.0);
                        robot.subsystem.transfer.setPower(-1.0);
                        robot.subsystem.shooter.setPower(-1.0);
                        crossReverseActive = true;
                    }
                } else {
                    if (crossReverseActive) {
                        robot.subsystem.shooter.stopShooter();
                        robot.subsystem.transfer.stopTransfer();
                        crossReverseActive = false;
                    }

                    //↓intaker部分-------------------------------------------------------------------
                    if (rightTriggerPressed) {
                        robot.subsystem.intaker.intakerIn();
                        robot.subsystem.transfer.startTransfer();
                    }
                    if (rightTriggerReleased) {
                        robot.subsystem.intaker.intakerArmStop();
                        robot.subsystem.transfer.stopTransfer();
                    }
                    //↑intaker部分-------------------------------------------------------------------

                    //↓发射部分-----------------------------------------------------------------------
                    if (ShooterOn && shooterPower != prevShooterPower) {
                        robot.subsystem.shooter.setPower(shooterPower);
                    }
                    //Shooter控制：LB只开关预热，LT执行shoot()（开shooter+转500ms transfer）
                    if (leftBumperPressed){
                        if (ShooterOn) {
                            robot.subsystem.shooter.stopShooter();
                            ShooterOn = false;
                        } else {
                            robot.subsystem.shooter.setPower(shooterPower);
                            ShooterOn = true;
                        }
                    }
                    if (leftTriggerPressed) robot.subsystem.commands.startAutoShoot();//发射
                    if (leftTriggerReleased) robot.subsystem.commands.stopAutoShoot();
                    //↑发射部分-----------------------------------------------------------------------

                    //手动控制飞轮版本的transfer：按住Triangle开，松开停
                    //（原 shooter.startTransfer() / stopTransfer() 已从 Shooter 删除）
                    // if (trianglePressed){
                    //     robot.subsystem.shooter.startTransfer();
                    // }
                    // if (triangleReleased){
                    //     robot.subsystem.shooter.stopTransfer();
                    // }
                }
                //↑上层部分///////////////////////////////////////////////////////////////////////////

                // 关 注 安 芷 喵 ， 关 注 安 芷 谢 谢 喵 ;

                //↓移动部分///////////////////////////////////////////////////////////////////////////
                robot.odo.update();

                double axial = -gamepad1.left_stick_y;
                double lateral = gamepad1.left_stick_x;
                double yaw = gamepad1.right_stick_x;

                robot.odoDrivetrain.driveRobotFieldCentricWithTeleOpHeadReset(
                        axial,
                        lateral,
                        yaw
                );

                Pose2D pose = robot.odo.getPosition();
                telemetry.addData("X (in)", "%.2f", pose.getX(DistanceUnit.INCH));
                telemetry.addData("Y (in)", "%.2f", pose.getY(DistanceUnit.INCH));
                telemetry.addData("Heading", "%.1f°", pose.getHeading(AngleUnit.DEGREES));
                telemetry.addData("Shooter Power", "%.2f (%s)", shooterPower,
                        crossReverseActive ? "REVERSE" : (ShooterOn ? "ON" : "OFF"));
                telemetry.addData("Shooter RPM", "%.0f", robot.subsystem.shooter.getMotorRPM());
                telemetry.addData("Axial", "%.2f", axial);
                telemetry.addData("Lateral", "%.2f", lateral);
                telemetry.addData("Yaw", "%.2f", yaw);
                if (robot.subsystem.cammera.Shootable(allianceColor)){
                    telemetry.addLine(allianceColor + " cluster  IS  detected");
                } else {
                    telemetry.addLine(allianceColor + " cluster  NOT detected");
                }
                telemetry.update();
                //↑移动部分///////////////////////////////////////////////////////////////////////////

            });
        } finally {
            //OpMode 结束时回收可能还在 sleep 的延时线程，避免它之后再去写 transfer
            stopShootThread();
            if (robot.odoDrivetrain != null) {
                robot.odoDrivetrain.stopMotor();
            }
        }
    }

    /**
     * 用左右 dpad 手动微调炮台：每按一次左/右 dpad，炮台逆/顺时针转 0.01 归一化位置。
     * <p>与 {@link Shooter#manualTurnner(Gamepad)} 的实现一致，只是把 up/down 键换成了 left/right。</p>
     */
    private void manualTurnner(Gamepad gamepad) {
        if (gamepad == null) return;
        boolean left = gamepad.dpadLeftWasPressed();
        boolean right = gamepad.dpadRightWasPressed();
        if (left && !right) {
            robot.subsystem.shooter.setTurnnerPosition(
                    robot.subsystem.shooter.turnnerPosition + 0.01 * Shooter.TURNNER_DIRECTION);
        } else if (right && !left) {
            robot.subsystem.shooter.setTurnnerPosition(
                    robot.subsystem.shooter.turnnerPosition - 0.01 * Shooter.TURNNER_DIRECTION);
        }
    }

    /** 手动回收 LT 的延时线程：先 interrupt 唤醒 sleep，再带上限 join 等它真正退出。 */
    private void stopShootThread() {
        if (shootThread == null) return;
        shootThread.interrupt();
        try {
            shootThread.join(SHOOT_THREAD_JOIN_TIMEOUT_MS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        if (shootThread.isAlive()) {
            //正常情况下不会走到这里：线程只在 sleep 中断时退出
            Log.w("Solo", "Shoot delay thread did not exit in time");
        }
        shootThread = null;
    }
    //Ciallo～ (∠・ω< )⌒★
    //我写得这么清晰还读不懂代码的是杂鱼吧~ zako~~ zako~~~


    public enum Alliance {
        RED, BLUE;
    }
}
