package org.firstinspires.ftc.teamcode.common.subsystem;

import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.TaskLoopFrame;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;
import java.util.Objects;

/** Aggregate commands are ordinary Java: direct subsystem calls, sleep and polling. */
public final class Commands {
    private final Intaker intaker;
    private final Shooter shooter;
    private final Transfer transfer;
    private final Cammera cammera;
    private final Runnable cancelWork;

    public Commands(Intaker intaker, Shooter shooter, Transfer transfer, Cammera cammera,
                    Runnable cancelWork) {
        this.intaker = Objects.requireNonNull(intaker, "intaker");
        this.shooter = Objects.requireNonNull(shooter, "shooter");
        this.transfer = transfer;
        this.cammera = Objects.requireNonNull(cammera, "cammera");
        this.cancelWork = Objects.requireNonNull(cancelWork, "cancelWork");
    }

    /** An ordinary command, useful between calls in a waypoint list; milliseconds. */
    @RemoteCommand
    public void waitMillis(@Param("millis") long millis) throws InterruptedException {
        if (millis < 0) throw new IllegalArgumentException("millis must be non-negative");
        CommandTasks.checkCancelled();
        Thread.sleep(millis);
    }

    public void Shoot(@Param("millis") long millis){
        try{
            shooter.setPower();
            waitMillis(800);
            transfer.startTransfer();
            waitMillis(millis);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } finally {
            shooter.stopShooter();
            transfer.stopTransfer();
        }
    }

    public void Intake(@Param("millis") long millis){
        try{
            intaker.intakerIn();
            waitMillis(800);
            transfer.startTransfer();
            waitMillis(millis);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } finally {
            intaker.intakerArmStop();
            transfer.stopTransfer();
        }
    }


    /** Example aggregate: spin up, wait for a bounded time, then stop. */
    @RemoteCommand
    public void shoot(@Param("rpm") double rpm,
                      @Param("spinupMillis") long spinupMillis,
                      @Param("feedMillis") long feedMillis) throws InterruptedException {
        if (!Double.isFinite(rpm) || rpm < 0 || spinupMillis < 0 || feedMillis < 0) {
            throw new IllegalArgumentException("rpm and durations must be finite/non-negative");
        }
        try {
            shooter.setTargetVelocity(rpm);
            Thread.sleep(spinupMillis);
            Thread.sleep(feedMillis);
        } finally {
            if (!CommandTasks.isCancelled()) {
                shooter.stopShooter();
            }
        }
    }

    /** Cancel sibling tasks/legacy flows before stopping intake and shooter, not the route. */
    @RemoteCommand
    public void stopAll() {
        CommandTasks.checkCancelled();
        cancelWork.run();
        try { intaker.intakerArmStop(); }
        finally {
            //FIXME transfer 待重新实现：原 shooter.stopTransfer() 已从 Shooter 删除
            shooter.stopShooter();
        }
    }

    private boolean isToShoot = false;

    public void startAutoShoot() {
        if (!isToShoot) {
            isToShoot = true;
            TaskLoopFrame.runOnce(() -> {
                transfer.stopTransfer(); //FIXME
                shooter.setPower();
                if (Robot.sleep(800) && isToShoot) transfer.startTransfer();
                isToShoot = false;
            });
        }
    }

    public void stopAutoShoot() {
        isToShoot = false;
        shooter.stopShooter();
        transfer.stopTransfer();
        shooter.Reset(); //发射完毕后归中炮台角度
    }


}
