package org.firstinspires.ftc.teamcode.common.subsystem;

import static org.firstinspires.ftc.teamcode.common.Globals.ShooterD;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterF;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterI;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterP;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.ServoImplEx;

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
        transferItself.setPower(0);

        turnner = robot.hardwareMap.get(ServoImplEx.class, Globals.turnner);
        setTurnnerPosition(0.5);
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

    public void setTurnnerPosition(double targetPosition){
        turnner.setPosition(targetPosition);
        turnnerPosition = targetPosition;
    }
    public String chooseTarget(double machinePosX, String AllianceColor) { //依据坐标与联盟颜色选择目标
        String target = "Maintain";
        if (machinePosX > 0) {
            if (AllianceColor == "BLUE") {
                target = "I";
            } else if (AllianceColor == "RED") {
                target = "IV";
            }
        } else if (machinePosX <= 0) {
            if (AllianceColor == "BLUE") {
                target = "II";
            } else if (AllianceColor == "RED") {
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
