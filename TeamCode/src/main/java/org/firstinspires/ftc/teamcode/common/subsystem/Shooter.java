package org.firstinspires.ftc.teamcode.common.subsystem;

import static org.firstinspires.ftc.teamcode.common.Globals.ShooterD;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterF;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterI;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterP;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;

import java.util.Objects;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

public class Shooter implements SubsystemLifecycle {
    public static double SHOOT_POWER = 0.935;
    //FIXME transfer 已从 Shooter 移除，以下 transfer 相关常量/字段暂不删除，待重新实现时使用
    public static final double TRANSFER_POWER = 1.0;
    public static final long TRANSFER_PRE_SHOOT_MS = 500L;

    private final DcMotorEx leftShooterItself;
    private final DcMotorEx rightShooterItself;
    private final DcMotorEx transferItself;
    private final ServoImplEx turnner;

    private volatile DcMotor.RunMode shooterMode;
    private DcMotor.RunMode transferMode;
    public double turnnerPosition = 0.5;
    /** 舵机实际可用的硬件 position 下限：对应舵机输出轴 0°（归一化位置 0）。 */
    public static final double TURNNER_SERVO_MIN_POSITION = 0.22;
    /** 舵机实际可用的硬件 position 上限：对应舵机输出轴 5 圈（归一化位置 1）。 */
    public static final double TURNNER_SERVO_MAX_POSITION = 0.78;
    /** 舵机实际可用的硬件 position 宽度。 */
    public static final double TURNNER_SERVO_POSITION_SPAN =
            TURNNER_SERVO_MAX_POSITION - TURNNER_SERVO_MIN_POSITION;
    /** 归一化中位：硬件行程中点，0.5 处炮台与车头同向。 */
    public static final double TURNNER_CENTER =
            (TURNNER_SERVO_MIN_POSITION + TURNNER_SERVO_MAX_POSITION) / 2.0;
    /** 舵机输出轴总行程：5 圈 = 1800°（归一化 position 0→1 对应舵机转过的角度）。 */
    public static final double TURNNER_SERVO_RANGE_DEG = 5.0 * 360.0;
    /** 舵机齿轮半径与炮台齿轮半径之比 11:12，外啮合齿轮减速且反向。 */
    public static final double TURNNER_GEAR_RATIO = 11.0 / 12.0;
    /** 炮台总行程：舵机行程经 11:12 齿轮减速后的角度，1800° × 11/12 = 1650°。 */
    public static final double TURNNER_RANGE_DEG = TURNNER_SERVO_RANGE_DEG * TURNNER_GEAR_RATIO;
    /**
     * 舵机 position 增大时炮台的旋转方向：逆时针为 +1，顺时针为 -1。
     * 11:12 外啮合齿轮会使炮台与舵机转向相反，因此在直接驱动时的 +1 基础上取 -1；
     * 实测反向时请翻转。
     */
    public static final double TURNNER_DIRECTION = -1.0;
    /** 舵机位于 0.5 时炮台相对车头朝向的机械偏移（度，逆时针为正）：归中时炮口逆时针偏 45°。 */
    public static final double TURNNER_ZERO_OFFSET_DEG = 45.0;
    /** 目标角度变化小于该值时不再下发，避免舵机抖动。 */
    private static final double AIM_DEADBAND_DEG = 0.25;
    /** 手动微调炮台时，每按一次 dpad 的归一化位置步长（0~1），当前对应舵机输出轴转一圈（360°）。 */
    public static final double TURNNER_MANUAL_STEP = 360.0 / TURNNER_SERVO_RANGE_DEG;

    private Robot robot;

    private final Object transferLock = new Object();
    private final ScheduledExecutorService transferScheduler = Executors.newSingleThreadScheduledExecutor(r -> {
        Thread thread = new Thread(r, "Shooter-TransferTimer");
        thread.setDaemon(true);
        return thread;
    });
    private long transferEpoch = 0;
    private boolean isShutdown = false;
    private boolean isRunning = false;

    private boolean transferIsRunning = false;
    static final double COUNTS_PER_MOTOR_REV = 28.0;
    /** 判断功率/速度是否为零时容忍的浮点误差。 */
    private static final double EPSILON = 1e-6;
    public double r = 0;

    public Shooter(Robot robot) {
        leftShooterItself = Objects.requireNonNull(
                robot.hardwareMap.get(DcMotorEx.class, Globals.leftShooter),
                "LeftShooter motor is missing: " + Globals.leftShooter);
        leftShooterItself.setDirection(Globals.LeftShooterMotorDirection);
        leftShooterItself.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftShooterItself.setPower(0);
        leftShooterItself.setMotorEnable();
        leftShooterItself.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        rightShooterItself = Objects.requireNonNull(
                robot.hardwareMap.get(DcMotorEx.class, Globals.rightShooter),
                "RightShooter motor is missing: " + Globals.rightShooter);
        rightShooterItself.setDirection(Globals.ShooterMotorDirection);
        rightShooterItself.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        rightShooterItself.setPower(0);
        rightShooterItself.setMotorEnable();
        rightShooterItself.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        this.robot = robot;

        updatePIDF();

        transferItself = Objects.requireNonNull(
                robot.hardwareMap.get(DcMotorEx.class, Globals.transfer),
                "Transfer motor is missing: " + Globals.transfer);
        transferItself.setDirection(Globals.TransferMotorDirection);
        transferItself.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;


        turnner = robot.hardwareMap.get(ServoImplEx.class, Globals.turnner);
        turnner.setPosition(toServoPosition(TURNNER_CENTER));
        turnnerPosition = TURNNER_CENTER;
    }



    private void setShooterMode(DcMotor.RunMode mode) {
        if (shooterMode != mode) {
            leftShooterItself.setMode(mode);
            rightShooterItself.setMode(mode);
            shooterMode = mode;
        }
    }

    @RemoteCommand
    public void updatePIDF() {
        CommandTasks.checkCancelled();
        PIDFCoefficients pidf = new PIDFCoefficients(ShooterP, ShooterI, ShooterD, ShooterF);
        leftShooterItself.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        rightShooterItself.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    /** 只负责切换模式并写入功率，不做取消检查，供内部与远程命令复用。 */
    private void applyShooterPower(double power) {
        setShooterMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        double effectivePower = Math.abs(power) <= EPSILON ? 0 : power;
        isRunning = effectivePower != 0;
        leftShooterItself.setPower(effectivePower);
        rightShooterItself.setPower(effectivePower);
    }

    /** 只负责切换模式并写入目标速度（由 RPM 换算），不做取消检查。 */
    private void applyShooterVelocity(double shooterRPM) {
        setShooterMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double effectiveRPM = Math.abs(shooterRPM) <= EPSILON ? 0 : shooterRPM;
        isRunning = effectiveRPM != 0;
        leftShooterItself.setVelocity(effectiveRPM / 60.0 * COUNTS_PER_MOTOR_REV);
        rightShooterItself.setVelocity(effectiveRPM / 60.0 * COUNTS_PER_MOTOR_REV);
    }

    @RemoteCommand
    public void setPower(@Param("power") double power) {
        CommandTasks.checkCancelled();
        applyShooterPower(power);
    }

    @RemoteCommand
    public void setTargetVelocity(@Param("shooterRPM") double shooterRPM) {
        CommandTasks.checkCancelled();
        applyShooterVelocity(shooterRPM);
    }

    @RemoteCommand
    public void setPower() {
        CommandTasks.checkCancelled();
        applyShooterPower(SHOOT_POWER);
    }

    @RemoteCommand
    public void setTurnnerPosition(@Param("targetPosition") double targetPosition){
        targetPosition = clampTurnnerPosition(targetPosition);
        turnner.setPosition(toServoPosition(targetPosition));
        turnnerPosition = targetPosition;
    }

    /** 把 0~1 的逻辑归一化位置映射为舵机实际可用的硬件 position（0.22 ~ 0.78）。 */
    private static double toServoPosition(double normalizedPosition) {
        return TURNNER_SERVO_MIN_POSITION
                + normalizedPosition * TURNNER_SERVO_POSITION_SPAN;
    }

    /**
     * 用 dpad 手动转动炮台：每按一次 dpad up 逆时针转 {@link #TURNNER_MANUAL_STEP}，
     * 每按一次 dpad down 顺时针转 {@link #TURNNER_MANUAL_STEP}。
     * <p>步长是归一化位置（0~1）的增量，乘 {@link #TURNNER_DIRECTION} 换算为实际方向后
     * 叠加到当前的 {@link #turnnerPosition}，并限制在 [0, 1] 内。需要在主循环中每轮调用一次。
     *
     * @param gamepad 读取 dpad up/down 的手柄
     */
    public void manualTurnner(Gamepad gamepad) {
        if (gamepad == null) return;
        boolean up = gamepad.dpadUpWasPressed();
        boolean down = gamepad.dpadDownWasPressed();
        if (up && !down) {
            setTurnnerPosition(clampTurnnerPosition(
                    turnnerPosition + 0.01 * TURNNER_DIRECTION));
        } else if (down && !up) {
            setTurnnerPosition(clampTurnnerPosition(
                    turnnerPosition - 0.01 * TURNNER_DIRECTION));
        }
    }

    private static double clampTurnnerPosition(double position) {
        return Math.max(0.0, Math.min(1.0, position));
    }

    /**
     * 让炮台对准指定的场地坐标。
     * <p>读取 {@link Robot#odo} 最近一次更新的机器人位姿（调用方需先在主循环中调用
     * {@code robot.odo.update()}），并沿最短旋转方向移动到目标朝向。
     * 目标与机器人重合时方位无定义，此时保持不动。
     */
    public void aimAtTarget(Pose2D targetPose) {
        if (targetPose == null) return;

        Pose2D robotPose = robot.odo.getPosition();
        aimAtTarget(targetPose, robotPose);
    }

    public void Reset(){
        setTurnnerPosition(0.5);
    }

    /**
     * 与 {@link #aimAtTarget(Pose2D)} 相同，但使用调用方传入的机器人位姿。
     * 可用于测试或外部已自行计算位姿的场景。
     */
    public void aimAtTarget(Pose2D targetPose, Pose2D robotPose) {
        if (targetPose == null || robotPose == null) return;

        double dx = targetPose.getX(DistanceUnit.INCH) - robotPose.getX(DistanceUnit.INCH);
        double dy = targetPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH);
        if (!Double.isFinite(dx) || !Double.isFinite(dy)
                || Math.hypot(dx, dy) < 1e-4) return;

        // 目标在场地坐标系下的方位角，减去车头朝向得到炮台相对车头的目标角度
        double targetBearingDeg = Math.toDegrees(Math.atan2(dy, dx));
        double robotHeadingDeg = robotPose.getHeading(AngleUnit.DEGREES);
        double desiredTurretAngleDeg = normalizeDegrees(
                targetBearingDeg - robotHeadingDeg - TURNNER_ZERO_OFFSET_DEG);

        // 当前已下发的炮台角度（逆时针为正）
        double currentAngleDeg =
                (turnnerPosition - TURNNER_CENTER) * TURNNER_RANGE_DEG * TURNNER_DIRECTION;

        // 在炮台总行程（±TURNNER_RANGE_DEG/2，当前为 ±825°）内枚举所有与目标等价的角
        // （相差 360° 整数倍），取与当前角度最接近的一个，即最短旋转方向。
        double halfRangeDeg = TURNNER_RANGE_DEG / 2.0;
        int minTurns = (int) Math.ceil((-halfRangeDeg - desiredTurretAngleDeg) / 360.0);
        int maxTurns = (int) Math.floor((halfRangeDeg - desiredTurretAngleDeg) / 360.0);
        double targetAngleDeg = Double.NaN;
        double bestDeltaDeg = Double.MAX_VALUE;
        for (int turns = minTurns; turns <= maxTurns; turns++) {
            double candidate = desiredTurretAngleDeg + 360.0 * turns;
            double absDelta = Math.abs(candidate - currentAngleDeg);
            if (absDelta < bestDeltaDeg) {
                bestDeltaDeg = absDelta;
                targetAngleDeg = candidate;
            }
        }
        if (Double.isNaN(targetAngleDeg) || bestDeltaDeg < AIM_DEADBAND_DEG) return;

        double targetPosition = TURNNER_CENTER
                + TURNNER_DIRECTION * targetAngleDeg / TURNNER_RANGE_DEG;
        targetPosition = Math.max(0.0, Math.min(1.0, targetPosition));
        setTurnnerPosition(targetPosition);
    }

    /**
     * 根据当前机器人位置与联盟颜色选中目标并自动瞄准。
     *
     * @param allianceColor "BLUE" 或 "RED"
     */
    public void autoAim(String allianceColor) {
        autoAim(robot.odo.getPosition(), allianceColor);
    }

    /**
     * 与 {@link #autoAim(String)} 相同，但使用调用方传入的机器人位姿来选择目标并瞄准。
     *
     * @param robotPose     机器人在场地坐标系中的位姿（含朝向）
     * @param allianceColor "BLUE" 或 "RED"
     */
    public void autoAim(Pose2D robotPose, String allianceColor) {
        if (robotPose == null) return;
        String targetName = chooseTarget(robotPose.getX(DistanceUnit.INCH), allianceColor);
        Pose2D targetPose = getTargetPose(targetName);
        if (targetPose == null) return; // Maintain 或未知目标：保持当前角度
        aimAtTarget(targetPose, robotPose);
        robot.telemetry.addData("Turret Target", targetName);
        robot.telemetry.addData("Turret Pos", turnnerPosition);
    }

    /** 四个目标的场地坐标（单位：英寸）：BLUE 在 y=+12（I/II），RED 在 y=-12（III/IV）。 */
    private static Pose2D getTargetPose(String target) {
        if (target == null) return null;
        switch (target) {
            case "I":
                return new Pose2D(DistanceUnit.INCH, 20, 12, AngleUnit.DEGREES, 0);
            case "II":
                return new Pose2D(DistanceUnit.INCH, -20, 12, AngleUnit.DEGREES, 0);
            case "III":
                return new Pose2D(DistanceUnit.INCH, -20, -12, AngleUnit.DEGREES, 0);
            case "IV":
                return new Pose2D(DistanceUnit.INCH, 20, -12, AngleUnit.DEGREES, 0);
            default:
                return null;
        }
    }

    /** 将角度归一化到 (-180, 180]。 */
    private static double normalizeDegrees(double degrees) {
        degrees %= 360.0;
        if (degrees > 180.0) degrees -= 360.0;
        if (degrees <= -180.0) degrees += 360.0;
        return degrees;
    }

    public String chooseTarget(double machinePosX, String AllianceColor) { //依据坐标与联盟颜色选择目标
        String target = "Maintain";
        if (machinePosX > 0) {
            if ("BLUE".equalsIgnoreCase(AllianceColor)) {
                target = "I";
            } else if ("RED".equalsIgnoreCase(AllianceColor)) {
                target = "IV";
            }
        } else if (machinePosX <= 0) {
            if ("BLUE".equalsIgnoreCase(AllianceColor)) {
                target = "II";
            } else if ("RED".equalsIgnoreCase(AllianceColor)) {
                target = "III";
            }
        } else {
            target = "Maintain";
        }
        return (target);
    }

    @RemoteCommand
    public void stopShooter(){
        applyShooterPower(0);
    }



    /**
     * 左右两个发射电机的平均 RPM。Direct status read, including from a command's polling loop. Publish it with
     * {@code telemetry.addData("shooter rpm", "%.0f rpm", shooter.getMotorRPM())}.
     */
    public double getMotorRPM() {
        CommandTasks.checkCancelled();
        return (leftShooterItself.getVelocity() + rightShooterItself.getVelocity())
                * 60.0 / COUNTS_PER_MOTOR_REV / 2.0;
    }

    public double getLeftMotorRPM() {
        CommandTasks.checkCancelled();
        return leftShooterItself.getVelocity() * 60.0 / COUNTS_PER_MOTOR_REV;
    }

    public double getRightMotorRPM() {
        CommandTasks.checkCancelled();
        return rightShooterItself.getVelocity() * 60.0 / COUNTS_PER_MOTOR_REV;
    }

//    已弃用
//    @RemoteCommand
//    public void shoot() {
//        shoot(SHOOT_POWER);
//    }
//
//    @RemoteCommand
//    public void shoot(@Param("power") double power) {
//        CommandTasks.checkCancelled();
//        setPower(power);
//
//    }

    /** Always stop the motor on OpMode shutdown, including after plain direct calls. */
    @Override
    public void onShutdown() {
        synchronized (transferLock) {
            isShutdown = true;
            transferEpoch++;
        }
        setShooterMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferScheduler.shutdownNow();
        setPower(0);
    }

    public boolean isRunning() {
        return isRunning;
    }
}
