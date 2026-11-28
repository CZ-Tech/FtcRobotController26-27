package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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
 * and the rest of Robot.init() are intentionally not initialized.</p>
 */
@TeleOp(name = "Solo", group = "TeleOp")
public class Solo extends RobotLinearOpMode {
    private static final double WHEEL_TEST_POWER = 0.25;
    private static final double SHOOTER_POWER_ADJUST_RATE = 0.1; // 每秒调节量

    private boolean ShooterOn = false;
    private double shooterPower = Shooter.SHOOT_POWER;
    private long lastLoopNs = 0;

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

            robot.odo.resetPosAndIMU();


            waitForStart();
            lastLoopNs = System.nanoTime();
            //shooter保持开启

            runWhileActive(() -> {
                /*
                    键位表
                    键位 │ 左右摇杆 │    左Bumper    │   左Trigger   │    Triangle    │    右Bumper     │  右Trigger  │   dpad up&down   │ Options+Share
                    ────┼─────────┼────────────────┼───────────────┼────────────────┼─────────────────┼─────────────┼──────────────────┼──────────────
                    指令 │ 移动机器 │ 开关shooter预热 │ 发射(shoot()) │ 按住手动transfer │ puller store/down│ 按住intaker │ 调发射功率(±0.1/s)│  重置车头朝向
                 */
                long nowNs = System.nanoTime();
                double dtSec = (nowNs - lastLoopNs) / 1_000_000_000.0;
                lastLoopNs = nowNs;

                if ((gamepad1.options && gamepad1.shareWasPressed()) || (gamepad1.optionsWasPressed() && gamepad1.share)){
                    robot.odoDrivetrain.resetYaw();
                }

                //Puller与Intake控制
                if (gamepad1.rightBumperWasPressed()) {
                    if (robot.subsystem.puller.getPullerState() == Puller.STATE_DOWN) {
                        robot.subsystem.puller.store();
                    } else {
                        robot.subsystem.puller.down();
                    }
                }

                if (gamepad1.rightTriggerWasPressed()) {
                    robot.subsystem.intaker.intakerIn();
                }
                if (gamepad1.rightTriggerWasReleased()) {
                    robot.subsystem.intaker.intakerArmStop();
                }

                //通过dpad up/down调节发射功率（每秒±0.1）
                double prevShooterPower = shooterPower;
                if (gamepad1.dpad_up && !gamepad1.dpad_down) {
                    shooterPower = Range.clip(shooterPower + SHOOTER_POWER_ADJUST_RATE * dtSec, 0.0, 1.0);
                } else if (gamepad1.dpad_down && !gamepad1.dpad_up) {
                    shooterPower = Range.clip(shooterPower - SHOOTER_POWER_ADJUST_RATE * dtSec, 0.0, 1.0);
                }
                if (ShooterOn && shooterPower != prevShooterPower) {
                    robot.subsystem.shooter.setPower(shooterPower);
                }

                //Shooter控制：LB只开关预热，LT执行shoot()（开shooter+转500ms transfer）
                if (gamepad1.leftBumperWasPressed()){
                    if (ShooterOn) {
                        robot.subsystem.shooter.stopShooter();
                        ShooterOn = false;
                    }
                    else {
                        robot.subsystem.shooter.setPower(shooterPower);
                        ShooterOn = true;
                    }
                }
                if (gamepad1.leftTriggerWasPressed()){
                    robot.subsystem.shooter.shoot(shooterPower);
                    ShooterOn = true;
                }

                //手动控制飞轮版本的transfer：按住Triangle开，松开停
                if (gamepad1.triangleWasPressed()){
                    robot.subsystem.shooter.startTransfer();
                }
                if (gamepad1.triangleWasReleased()){
                    robot.subsystem.shooter.stopTransfer();
                }

                //移动部分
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
                telemetry.addData("Shooter Power", "%.2f (%s)", shooterPower, ShooterOn ? "ON" : "OFF");
                telemetry.addData("Shooter RPM", "%.0f", robot.subsystem.shooter.getMotorRPM());
                telemetry.addData("Axial", "%.2f", axial);
                telemetry.addData("Lateral", "%.2f", lateral);
                telemetry.addData("Yaw", "%.2f", yaw);
                telemetry.update();

            });
        } finally {
            if (robot.odoDrivetrain != null) {
                robot.odoDrivetrain.stopMotor();
            }
        }
    }
}
