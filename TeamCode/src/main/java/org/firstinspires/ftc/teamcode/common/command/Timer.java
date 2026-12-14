package org.firstinspires.ftc.teamcode.common.command;

public class Timer {
    private long time0 = 0;
    private long timeToWait;

    public Timer(long timeToWait) {
        time0 = System.nanoTime();
        this.timeToWait = timeToWait;
    }

    public boolean isArrived() {
        return System.nanoTime() - time0 >= timeToWait;
    }
}
