package org.firstinspires.ftc.teamcode.opmode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.common.Globals;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * 逐件电机手动测试：每个电机绑定一个手柄按钮，按住按预设方向以半功率旋转，松开停止。
 */
@TeleOp(name = "AllTest", group = "Test")
public class AllTest extends LinearOpMode {
    private static final double TEST_POWER = 0.5;

    private static final class MotorEntry {
        final String buttonLabel;
        final String displayName;
        final String hardwareName;
        final DcMotorSimple.Direction direction;
        final BooleanSupplier pressed;
        final DcMotorEx motor;

        MotorEntry(String buttonLabel,
                   String displayName,
                   String hardwareName,
                   DcMotorSimple.Direction direction,
                   BooleanSupplier pressed,
                   DcMotorEx motor) {
            this.buttonLabel = buttonLabel;
            this.displayName = displayName;
            this.hardwareName = hardwareName;
            this.direction = direction;
            this.pressed = pressed;
            this.motor = motor;
        }
    }

    @Override
    public void runOpMode() {
        List<MotorEntry> entries = new ArrayList<>();
        entries.add(bind("X (Square)", "LeftFront", Globals.LeftFrontMotor,
                Globals.LeftFrontMotorDirection, () -> gamepad1.x));
        entries.add(bind("Y (Triangle)", "RightFront", Globals.RightFrontMotor,
                Globals.RightFrontMotoDirection, () -> gamepad1.y));
        entries.add(bind("A (Cross)", "LeftBack", Globals.LeftBackMotor,
                Globals.LeftBackMotorDirection, () -> gamepad1.a));
        entries.add(bind("B (Circle)", "RightBack", Globals.RightBackMotor,
                Globals.RightBackMotorDirection, () -> gamepad1.b));
        entries.add(bind("Dpad Up", "Intaker", Globals.intaker,
                Globals.IntakerMotorDirection, () -> gamepad1.dpad_up));
        entries.add(bind("Dpad Right", "RightShooter", Globals.rightShooter,
                Globals.ShooterMotorDirection, () -> gamepad1.dpad_right));
        entries.add(bind("Dpad Left", "LeftShooter", Globals.leftShooter,
                Globals.LeftShooterMotorDirection, () -> gamepad1.dpad_left));
        entries.add(bind("Dpad Down", "Transfer", Globals.transfer,
                Globals.TransferMotorDirection, () -> gamepad1.dpad_down));

        telemetry.addLine("AllTest Ready (Hold button -> power " + TEST_POWER + ")");
        for (MotorEntry entry : entries) {
            telemetry.addData(entry.buttonLabel, "%s [%s] dir=%s %s",
                    entry.displayName,
                    entry.hardwareName,
                    entry.direction,
                    entry.motor == null ? "(MISSING)" : "(OK)");
        }
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                telemetry.addLine("Hold button to spin at " + TEST_POWER + " power");
                for (MotorEntry entry : entries) {
                    if (entry.motor == null) {
                        telemetry.addData(entry.buttonLabel, "%s [%s] MISSING",
                                entry.displayName, entry.hardwareName);
                        continue;
                    }
                    double power = entry.pressed.getAsBoolean() ? TEST_POWER : 0.0;
                    entry.motor.setPower(power);
                    telemetry.addData(entry.buttonLabel, "%s [%s] %s pwr=%.2f pos=%d",
                            entry.displayName,
                            entry.hardwareName,
                            entry.direction,
                            power,
                            entry.motor.getCurrentPosition());
                }
                telemetry.update();
            }
        } finally {
            for (MotorEntry entry : entries) {
                if (entry.motor != null) {
                    entry.motor.setPower(0);
                }
            }
        }
    }

    private MotorEntry bind(String buttonLabel,
                            String displayName,
                            String hardwareName,
                            DcMotorSimple.Direction direction,
                            BooleanSupplier pressed) {
        DcMotorEx motor;
        try {
            motor = hardwareMap.get(DcMotorEx.class, hardwareName);
            motor.setDirection(direction);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0);
        } catch (IllegalArgumentException e) {
            motor = null;
        }
        return new MotorEntry(buttonLabel, displayName, hardwareName, direction, pressed, motor);
    }
}
