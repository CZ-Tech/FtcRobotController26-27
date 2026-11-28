package org.firstinspires.ftc.teamcode.common.subsystem;

import static org.firstinspires.ftc.teamcode.common.Globals.ShooterD;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterF;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterI;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterP;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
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
    public static final double SHOOT_POWER = 1.0;
    public static final double TRANSFER_POWER = 1.0;
    public static final long TRANSFER_PRE_SHOOT_MS = 500L;

    private final DcMotorEx leftShooterItself;
    private final DcMotorEx rightShooterItself;
    private final DcMotorEx transferItself;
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
        leftShooterItself = Objects.requireNonNull(
                robot.hardwareMap.get(DcMotorEx.class, Globals.leftShooter),
                "LeftShooter motor is missing: " + Globals.leftShooter);

        leftShooterItself.setPower(0);
        leftShooterItself.setDirection(DcMotorSimple.Direction.REVERSE);

        rightShooterItself = Objects.requireNonNull(
                robot.hardwareMap.get(DcMotorEx.class, Globals.rightShooter),
                "RightShooter motor is missing: " + Globals.rightShooter);
        rightShooterItself.setPower(0);
        rightShooterItself.setDirection(DcMotorSimple.Direction.FORWARD);

        updatePIDF();

        transferItself = Objects.requireNonNull(
                robot.hardwareMap.get(DcMotorEx.class, Globals.transfer),
                "Transfer motor is missing: " + Globals.transfer);
        transferItself.setPower(0);
        transferItself.setDirection(Globals.TransferMotorDirection);

        leftShooterItself.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftShooterItself.setMotorEnable();
        leftShooterItself.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        rightShooterItself.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooterItself.setMotorEnable();
        rightShooterItself.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @RemoteCommand
    public void updatePIDF() {
        CommandTasks.checkCancelled();
        PIDFCoefficients pidf = new PIDFCoefficients(ShooterP, ShooterI, ShooterD, ShooterF);
        leftShooterItself.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        rightShooterItself.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidf);
    }
    @RemoteCommand
    public void setPower(@Param("power") double power){
        CommandTasks.checkCancelled();
        leftShooterItself.setPower(power);
        rightShooterItself.setPower(power);
    }

    @RemoteCommand
    public void setTargetVelocity(@Param("shooterRPM") double shooterRPM) {
        CommandTasks.checkCancelled();
        isRunning = true;
        leftShooterItself.setVelocity(shooterRPM / 60.0 * COUNTS_PER_MOTOR_REV);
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
        return leftShooterItself.getVelocity() * 60.0 / COUNTS_PER_MOTOR_REV;
    }
    public double getLeftMotorRPM() {
        CommandTasks.checkCancelled();
        return leftShooterItself.getVelocity() * 60.0 / COUNTS_PER_MOTOR_REV;
    }
    public double getRightMotorRPM() {
        CommandTasks.checkCancelled();
        return rightShooterItself.getVelocity() * 60.0 / COUNTS_PER_MOTOR_REV;
    }


    @RemoteCommand
    public void shoot() {
        CommandTasks.checkCancelled();
        setPower(SHOOT_POWER);
        final long token;
        synchronized (transferLock) {
            if (isShutdown) return;
            token = ++transferEpoch;
            transferIsRunning = true;
            transferItself.setPower(TRANSFER_POWER);
            transferScheduler.schedule(() -> {
                synchronized (transferLock) {
                    if (!isShutdown && transferEpoch == token) {
                        transferIsRunning = false;
                        transferItself.setPower(0);
                    }
                }
            }, TRANSFER_PRE_SHOOT_MS, TimeUnit.MILLISECONDS);
        }
    }

    @RemoteCommand
    public void startTransfer() {
        CommandTasks.checkCancelled();
        synchronized (transferLock) {
            transferEpoch++;
            transferIsRunning = true;
            transferItself.setPower(TRANSFER_POWER);
        }
    }

    @RemoteCommand
    public void stopTransfer() {
        CommandTasks.checkCancelled();
        synchronized (transferLock) {
            transferEpoch++;
            transferIsRunning = false;
            transferItself.setPower(0);
        }
    }

    @RemoteCommand
    public void setTransferVelocity(@Param("transferRPM") double transferRPM) {
        CommandTasks.checkCancelled();
        synchronized (transferLock) {
            transferEpoch++;
            transferIsRunning = true;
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