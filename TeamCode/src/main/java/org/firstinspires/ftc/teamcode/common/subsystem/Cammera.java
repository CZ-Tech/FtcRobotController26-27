package org.firstinspires.ftc.teamcode.common.subsystem;

import android.util.Size;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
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

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(buildPerTagLibrary())
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(robot.hardwareMap.get(WebcamName.class, Globals.logiC270))
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(aprilTag)
                .build();
    }

    /**
     * 返回当前相机视野里识别到的所有 AprilTag 编号，已去重并按升序排列。
     * 相机还没初始化、没有识别到任何 tag 时返回空列表。
     * 必须在 {@link #initAprilTag()} 之后调用。
     */
    public List<Integer> getDetectedTagIds() {
        List<Integer> ids = new ArrayList<>();
        if (aprilTag == null) return ids;

        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection instanceof AprilTagSingleDetection) {
                int id = ((AprilTagSingleDetection) detection).id;
                if (!ids.contains(id)) ids.add(id);
            }
        }
        Collections.sort(ids);
        return ids;
    }

    /**
     * 根据 {@link #getDetectedTagIds()} 返回的编号，判断当前视野里是否出现了属于指定联盟的簇。
     * 分两步：先把编号映射成视野里出现的簇，再看这些簇里有没有属于 AllianceColor 的；
     * 有则返回 true，否则返回 false。
     * "RED" 只认 RED SCORING / RED AUDIENCE，"BLUE" 只认 BLUE AUDIENCE / BLUE SCORING；
     * Sample 的 "Center Goal" 簇不属于任何联盟，不算命中。
     *
     * @param detectedTagIds {@link #getDetectedTagIds()} 的返回值，可为 null 或空列表
     * @param AllianceColor "RED" 或 "BLUE"
     */
    public boolean Shootable(List<Integer> detectedTagIds, String AllianceColor) {
        if (detectedTagIds == null || detectedTagIds.isEmpty() || AllianceColor == null) return false;

        // 第一步：编号 -> 当前视野里出现的簇（去重）
        // 簇的成员编号定义在当前赛季游戏库中：BioBuzz 30-33/34-37/38-41/42-45 各为一簇，
        // Sample 的 581/582 组成 "Center Goal" 簇。
        List<String> clusters = new ArrayList<>();
        AprilTagLibrary gameLibrary = AprilTagGameDatabase.getCurrentGameTagLibrary();
        for (Integer id : detectedTagIds) {
            if (id == null) continue;
            AprilTagClusterMetadata cluster = gameLibrary.lookupCluster(id);
            if (cluster != null && !clusters.contains(cluster.name)) {
                clusters.add(cluster.name);
            }
        }

        // 第二步：簇 -> 是否属于当前联盟
        for (String cluster : clusters) {
            if (cluster.startsWith(AllianceColor)) return true;
        }
        return false;
    }

    /**
     * 默认的当前赛季标签库把 BioBuzz 的 30-45 号、Sample 的 581/582 号做成了 cluster，
     * cluster 结果里不带单个 tag 的编号。这里把这些 tag 和 583-586 都按单个 tag 加入，
     * 这样每个被看到的 tag 都会以 {@link AprilTagSingleDetection} 返回，能拿到具体 id。
     * 不在这个库里的 36h11 tag 仍然会被识别，只是 metadata 为 null、id 照样返回。
     */
    private static AprilTagLibrary buildPerTagLibrary() {
        AprilTagLibrary.Builder builder = new AprilTagLibrary.Builder();
        // BioBuzz 2026-27：30-33 RED SCORING、34-37 RED AUDIENCE、38-41 BLUE AUDIENCE、42-45 BLUE SCORING，每个 3.25 英寸
        for (int id = 30; id <= 45; id++) {
            builder.addTag(id, "BioBuzz_" + id, 3.25, DistanceUnit.INCH);
        }
        // Sample 库：581/582 默认是 "Center Goal" 簇（3 英寸），583-586 本身是单个 tag
        builder.addTag(581, "CenterGoal_L", 3.0, DistanceUnit.INCH);
        builder.addTag(582, "CenterGoal_R", 3.0, DistanceUnit.INCH);
        builder.addTag(583, "Robbie", 2.0, DistanceUnit.INCH);
        builder.addTag(584, "Number 5", 4.0, DistanceUnit.INCH);
        builder.addTag(585, "C3PO", 6.0, DistanceUnit.INCH);
        builder.addTag(586, "K9", 6.0, DistanceUnit.INCH);
        return builder.build();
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
