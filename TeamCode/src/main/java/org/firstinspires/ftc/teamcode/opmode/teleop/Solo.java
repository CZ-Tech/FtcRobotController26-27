package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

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

    private boolean ShooterOn = false;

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
            //shooter保持开启

            runWhileActive(() -> {
                /*
                    键位表
                    键位 │ 左右摇杆 │    左Bumper    │   左Trigger   │    Triangle    │    右Bumper     │  右Trigger  │ dpad up&down │ Options+Share
                    ────┼─────────┼────────────────┼───────────────┼────────────────┼─────────────────┼─────────────┼──────────────┼──────────────
                    指令 │ 移动机器 │ 开关shooter预热 │ 发射(shoot()) │ 按住手动transfer │ puller store/down│ 按住intaker │ 升或者降puller │  重置车头朝向
                 */
                if ((gamepad1.options && gamepad1.shareWasPressed()) || (gamepad1.optionsWasPressed() && gamepad1.share)){
                    robot.odoDrivetrain.resetYaw();
                }

                //Puller与Intake控制
                int current = robot.subsystem.puller.getPullerState();
                int next = current;

                if (gamepad1.dpadUpWasPressed() && current < Puller.STATE_UP) {
                    next = current + 1;
                }
                if (gamepad1.dpadDownWasPressed() && current > Puller.STATE_DOWN) {
                    next = current - 1;
                }

                if (next != current) {
                    robot.subsystem.puller.setState(next);
                }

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

                //Shooter控制：LB只开关预热，LT执行shoot()（开shooter+转500ms transfer）
                if (gamepad1.leftBumperWasPressed()){
                    if (ShooterOn) {
                        robot.subsystem.shooter.stopShooter();
                        ShooterOn = false;
                    }
                    else {
                        robot.subsystem.shooter.setPower(Shooter.SHOOT_POWER);
                        ShooterOn = true;
                    }
                }
                if (gamepad1.leftTriggerWasPressed()){
                    robot.subsystem.shooter.shoot();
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
