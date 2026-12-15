package org.firstinspires.ftc.teamcode.common.subsystem;

import android.util.Size;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Objects;
import java.util.concurrent.TimeUnit;

/**
 * 摄像头子系统：自己创建并持有相机（{@link VisionPortal}）与 AprilTag 处理器
 * （{@link AprilTagProcessor}）。
 * 构造时不会打开摄像头，避免没有摄像头硬件的 OpMode 初始化失败；
 * 需要视觉功能时再调用 {@link #initAprilTag()} 或 {@link #initManualExposure(int, int)}。
 */
public class Cammera implements SubsystemLifecycle {
    private final Robot robot;

    /** 相机；打开成功后非 null，关闭后失效，再次使用需重新调用 {@link #initAprilTag()}。 */
    public VisionPortal visionPortal;
    /** AprilTag 处理器，与 visionPortal 一起创建；检测结果用 {@code aprilTag.getDetections()} 读取。 */
    public AprilTagProcessor aprilTag;

    public Cammera(Robot robot) {
        this.robot = Objects.requireNonNull(robot, "robot");
    }

    /** 创建 AprilTag 处理器，打开摄像头并开始推流。 */
    @RemoteCommand
    public void initAprilTag() {
        CommandTasks.checkCancelled();

        aprilTag = new AprilTagProcessor.Builder().build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(robot.hardwareMap.get(WebcamName.class, Globals.logiC270))
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(aprilTag)
                .build();
    }

    /** 打开摄像头并设置手动曝光，之后可继续添加视觉处理器。 */
    @RemoteCommand
    public void initManualExposure(@Param("exposureMs") int exposureMs, @Param("gain") int gain) {
        if (exposureMs < 0 || gain < 0) {
            throw new IllegalArgumentException("exposureMs and gain must be non-negative");
        }
        CommandTasks.checkCancelled();
        initAprilTag();

        // 相机还没开始推流时无法获取曝光/增益控制，先等它打开
        while (!CommandTasks.isCancelled()
                && !robot.opMode.isStopRequested()
                && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            robot.sleep(20);
        }
        if (CommandTasks.isCancelled() || robot.opMode.isStopRequested()) {
            CommandTasks.checkCancelled();
            return;
        }

        ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
        if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
            exposureControl.setMode(ExposureControl.Mode.Manual);
            robot.sleep(50);
        }
        exposureControl.setExposure((long) exposureMs, TimeUnit.MILLISECONDS);
        robot.sleep(20);
        GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
        gainControl.setGain(gain);
        robot.sleep(20);
    }

    /** 关闭摄像头并释放 VisionPortal；重复调用是安全的。 */
    @RemoteCommand
    public void close() {
        CommandTasks.checkCancelled();
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    /** 直接读取摄像头当前状态，可用于 telemetry。 */
    public VisionPortal.CameraState getCameraState() {
        if (visionPortal != null) return visionPortal.getCameraState();
        return null;
    }

    @Override
    public void onShutdown() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
