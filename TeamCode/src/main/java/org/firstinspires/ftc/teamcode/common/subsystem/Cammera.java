package org.firstinspires.ftc.teamcode.common.subsystem;

import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;
import org.firstinspires.ftc.teamcode.common.vision.Vision;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.Objects;

/**
 * 摄像头子系统：持有机器人的 {@link Vision}，负责摄像头的打开、关闭与曝光设置。
 * 构造时不会打开摄像头，避免没有摄像头硬件的 OpMode 初始化失败；
 * 需要视觉功能时再调用 {@link #initAprilTag()} 或 {@link #initManualExposure(int, int)}。
 */
public class Cammera implements SubsystemLifecycle {
    private final Robot robot;
    private final Vision vision;

    public Cammera(Robot robot) {
        this.robot = Objects.requireNonNull(robot, "robot");
        this.vision = new Vision(robot);
        robot.vision = vision;
    }

    /** 打开摄像头并启动 AprilTag 处理。 */
    @RemoteCommand
    public void initAprilTag() {
        CommandTasks.checkCancelled();
        vision.initAprilTag();
    }

    /** 打开摄像头并设置手动曝光，之后可继续添加视觉处理器。 */
    @RemoteCommand
    public void initManualExposure(@Param("exposureMs") int exposureMs, @Param("gain") int gain) {
        if (exposureMs < 0 || gain < 0) {
            throw new IllegalArgumentException("exposureMs and gain must be non-negative");
        }
        CommandTasks.checkCancelled();
        vision.initAprilTag();
        vision.setManualExposure(exposureMs, gain);
    }

    /** 关闭摄像头并释放 VisionPortal；重复调用是安全的。 */
    @RemoteCommand
    public void close() {
        CommandTasks.checkCancelled();
        vision.close();
    }

    /** 直接读取摄像头当前状态，可用于 telemetry。 */
    public VisionPortal.CameraState getCameraState() {
        return vision.getCameraState();
    }

    @Override
    public void onShutdown() {
        vision.close();
    }
}
