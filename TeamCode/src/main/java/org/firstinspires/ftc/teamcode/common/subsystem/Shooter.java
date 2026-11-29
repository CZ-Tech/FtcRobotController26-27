package org.firstinspires.ftc.teamcode.common.subsystem;

import static org.firstinspires.ftc.teamcode.common.Globals.ShooterD;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterF;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterI;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterP;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;

import java.util.Objects;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

public class Shooter implements SubsystemLifecycle {
    public static final double SHOOT_POWER = 0.935;
    public static final double TRANSFER_POWER = 1.0;
    public static final long TRANSFER_PRE_SHOOT_MS = 500L;

    private final DcMotorEx rightShooterItself;
    private final DcMotorEx transferItself;
    private volatile DcMotor.RunMode shooterMode;
    private DcMotor.RunMode transferMode;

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
    public double r = 0;

    public Shooter(Robot robot) {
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
    }

    private void setShooterMode(DcMotor.RunMode mode) {
        if (shooterMode != mode) {
            rightShooterItself.setMode(mode);
            shooterMode = mode;
        }
    }

    private void setTransferMode(DcMotor.RunMode mode) {
        if (transferMode != mode) {
            transferItself.setMode(mode);
            transferMode = mode;
        }
    }

    @RemoteCommand
    public void updatePIDF() {
        CommandTasks.checkCancelled();
        PIDFCoefficients pidf = new PIDFCoefficients(ShooterP, ShooterI, ShooterD, ShooterF);
        rightShooterItself.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    @RemoteCommand
    public void setPower(@Param("power") double power) {
        CommandTasks.checkCancelled();
        setShooterMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightShooterItself.setPower(power);
    }

    @RemoteCommand
    public void setTargetVelocity(@Param("shooterRPM") double shooterRPM) {
        CommandTasks.checkCancelled();
        isRunning = true;
        setShooterMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooterItself.setVelocity(shooterRPM / 60.0 * COUNTS_PER_MOTOR_REV);
    }

    @RemoteCommand
    public void stopShooter(){
        setPower(0);
    }

    /**
     * Direct status read, including from a command's polling loop. Publish it with
     * {@code telemetry.addData("shooter rpm", "%.0f rpm", shooter.getMotorRPM())}.
     */
    public double getMotorRPM() {
        CommandTasks.checkCancelled();
        return rightShooterItself.getVelocity() * 60.0 / COUNTS_PER_MOTOR_REV;
    }

    public double getRightMotorRPM() {
        CommandTasks.checkCancelled();
        return rightShooterItself.getVelocity() * 60.0 / COUNTS_PER_MOTOR_REV;
    }


    @RemoteCommand
    public void shoot() {
        shoot(SHOOT_POWER);
    }

    @RemoteCommand
    public void shoot(@Param("power") double power) {
        CommandTasks.checkCancelled();
        setPower(power);
        final long token;
        synchronized (transferLock) {
            if (isShutdown) return;
            token = ++transferEpoch;
            transferIsRunning = true;
            setTransferMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferItself.setPower(TRANSFER_POWER);
            robot.subsystem.intaker.intakerIn();
            transferScheduler.schedule(() -> {
                synchronized (transferLock) {
                    if (!isShutdown && transferEpoch == token) {
                        transferIsRunning = false;
                        setTransferMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                        transferItself.setPower(0);
                        robot.subsystem.intaker.intakerArmStop();
                    }
                }
            }, TRANSFER_PRE_SHOOT_MS, TimeUnit.MILLISECONDS);
        }
    }

    @RemoteCommand
    public void setTransferPower(@Param("power") double power) {
        CommandTasks.checkCancelled();
        synchronized (transferLock) {
            transferEpoch++;
            transferIsRunning = power != 0;
            setTransferMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferItself.setPower(power);
        }
    }

    @RemoteCommand
    public void startTransfer() {
        CommandTasks.checkCancelled();
        synchronized (transferLock) {
            transferEpoch++;
            transferIsRunning = true;
            setTransferMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferItself.setPower(TRANSFER_POWER);
            robot.subsystem.intaker.intakerIn();
        }
    }

    @RemoteCommand
    public void stopTransfer() {
        CommandTasks.checkCancelled();
        synchronized (transferLock) {
            transferEpoch++;
            transferIsRunning = false;
            setTransferMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferItself.setPower(0);
            robot.subsystem.intaker.intakerArmStop();
        }
    }

    @RemoteCommand
    public void setTransferVelocity(@Param("transferRPM") double transferRPM) {
        CommandTasks.checkCancelled();
        synchronized (transferLock) {
            transferEpoch++;
            transferIsRunning = true;
            setTransferMode(DcMotor.RunMode.RUN_USING_ENCODER);
            transferItself.setVelocity(transferRPM / 60.0 * COUNTS_PER_MOTOR_REV);
        }
    }
    /** Always stop the motor on OpMode shutdown, including after plain direct calls. */
    @Override
    public void onShutdown() {
        synchronized (transferLock) {
            isShutdown = true;
            transferEpoch++;
        }
        transferScheduler.shutdownNow();
        try { setPower(0); }
        finally { stopTransfer(); }
    }
}