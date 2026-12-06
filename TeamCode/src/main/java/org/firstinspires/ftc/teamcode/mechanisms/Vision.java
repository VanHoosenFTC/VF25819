
package org.firstinspires.ftc.teamcode.mechanisms;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.teamcode.data.Alliance;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.robot.Mechanism;

@Configurable
public class Vision implements Mechanism {

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    private boolean isInitialized = false;
    private boolean exposureConfigured = false;

    // ==========================================
    // CAMERA CONFIGURATION
    // ==========================================

    public static String CAMERA_NAME = "Webcam 1";

    public static int CAMERA_WIDTH = 640;
    public static int CAMERA_HEIGHT = 480;

    public static float DECIMATION = 3.0f;

    public static boolean ENABLE_LIVE_VIEW = false;
    public static boolean ENABLE_DRAWING = false;

    public static boolean USE_MANUAL_EXPOSURE = true;

    public static long EXPOSURE_MS = 6;
    public static int CAMERA_GAIN = 250;

    public static double MAX_FRAME_AGE_MS = 250.0;

    // Convert FTC bearing to Limelight-style TX.
    public static double TX_SIGN = -1.0;

    // Camera alignment adjustments.
    public static double TX_OFFSET_DEG = 0.0;
    public static double TY_OFFSET_DEG = 0.0;
    public static double PITCH_OFFSET_DEG = 0.0;
    public static double ROLL_OFFSET_DEG = 0.0;

    // ==========================================
    // HIVE ORIENTATION CONFIGURATION
    // ==========================================

    public static boolean useRollCheck = true;
    public static boolean usePitchCheck = false;
    public static boolean useYCheck = false;

    public static double TILT_UP_MAX_ROLL_DEG = 90.0;
    public static double TILT_UP_MIN_PITCH_DEG = 3.0;
    public static double TILT_UP_MAX_TY_DEG = 15.0;

    public static double MIN_CLUSTER_PERCENT = 25.0;

    // ==========================================
    // FRAME CACHE
    // ==========================================

    private List<AprilTagDetection> cachedDetections =
            Collections.emptyList();

    private List<AprilTagClusterDetection> cachedClusters =
            Collections.emptyList();

    private long lastFrameTime = 0;

    private long processedFrameCount = 0;

    private double lastProcessingTimeMs = 0.0;

    private float appliedDecimation = -1.0f;

    private String exposureStatus = "Not configured";

    // Cached target for each target group.
    private final AprilTagClusterDetection[] groupTargets =
            new AprilTagClusterDetection[
                    TargetGroup.values().length
                    ];

    // Cached best alliance targets.
    private AprilTagClusterDetection bestRedCluster;
    private AprilTagClusterDetection bestBlueCluster;

    // ==========================================
    // HIVE TARGET GROUPS
    // ==========================================

    public enum TargetGroup {

        RED_SCORING(
                Alliance.RED,
                "RED SCORING"
        ),

        RED_AUDIENCE(
                Alliance.RED,
                "RED AUDIENCE"
        ),

        BLUE_AUDIENCE(
                Alliance.BLUE,
                "BLUE AUDIENCE"
        ),

        BLUE_SCORING(
                Alliance.BLUE,
                "BLUE SCORING"
        );

        public final Alliance alliance;
        public final String clusterName;

        TargetGroup(
                Alliance alliance,
                String clusterName
        ) {
            this.alliance = alliance;
            this.clusterName = clusterName;
        }
    }

    private static final TargetGroup[] TARGET_GROUPS =
            TargetGroup.values();

    public Vision() {
    }

    // ==========================================
    // INITIALIZATION
    // ==========================================

    public void initialize() {
        ensureInitialized();
    }

    private void ensureInitialized() {

        if (isInitialized) {
            return;
        }

        WebcamName webcam = RobotController.hardwareMap()
                .get(WebcamName.class, CAMERA_NAME);

        aprilTag = new AprilTagProcessor.Builder()
                .setTagFamily(
                        AprilTagProcessor.TagFamily.TAG_36h11
                )
                .setTagLibrary(
                        AprilTagGameDatabase
                                .getBioBuzzTagLibrary()
                )
                .setOutputUnits(
                        DistanceUnit.METER,
                        AngleUnit.DEGREES
                )
                .setDrawTagID(ENABLE_DRAWING)
                .setDrawTagOutline(ENABLE_DRAWING)
                .setDrawAxes(ENABLE_DRAWING)
                .setDrawCubeProjection(false)
                .build();

        aprilTag.setDecimation(DECIMATION);

        appliedDecimation = DECIMATION;

        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(
                        new Size(
                                CAMERA_WIDTH,
                                CAMERA_HEIGHT
                        )
                )
                .setStreamFormat(
                        VisionPortal.StreamFormat.MJPEG
                )
                .enableLiveView(ENABLE_LIVE_VIEW)
                .addProcessor(aprilTag)
                .build();

        exposureConfigured = false;
        exposureStatus = "Waiting for camera";

        isInitialized = true;
    }

    // ==========================================
    // CAMERA STATUS
    // ==========================================

    public boolean isCameraReady() {

        ensureInitialized();

        return visionPortal.getCameraState()
                == VisionPortal.CameraState.STREAMING;
    }

    public double getFPS() {

        ensureInitialized();

        return visionPortal.getFps();
    }

    public String getCameraState() {

        ensureInitialized();

        return visionPortal.getCameraState().toString();
    }

    public String getExposureStatus() {
        return exposureStatus;
    }

    // ==========================================
    // CAMERA EXPOSURE
    // ==========================================

    /**
     * Configures exposure once the webcam is streaming.
     *
     * No sleeps or waiting loops are used.
     */
    public void configureExposure() {

        if (!isCameraReady()) {
            return;
        }

        if (!USE_MANUAL_EXPOSURE) {

            exposureConfigured = true;
            exposureStatus = "Automatic exposure";

            return;
        }

        try {

            ExposureControl exposure =
                    visionPortal.getCameraControl(
                            ExposureControl.class
                    );

            GainControl gain =
                    visionPortal.getCameraControl(
                            GainControl.class
                    );

            boolean manualApplied = false;

            if (exposure != null &&
                    exposure.isModeSupported(
                            ExposureControl.Mode.Manual
                    )) {

                boolean manualMode =
                        exposure.getMode()
                                == ExposureControl.Mode.Manual;

                if (!manualMode) {

                    manualMode = exposure.setMode(
                            ExposureControl.Mode.Manual
                    );
                }

                if (manualMode) {

                    long minExposure =
                            exposure.getMinExposure(
                                    TimeUnit.MILLISECONDS
                            );

                    long maxExposure =
                            exposure.getMaxExposure(
                                    TimeUnit.MILLISECONDS
                            );

                    long requestedExposure =
                            Math.max(
                                    minExposure,
                                    Math.min(
                                            maxExposure,
                                            EXPOSURE_MS
                                    )
                            );

                    manualApplied = exposure.setExposure(
                            requestedExposure,
                            TimeUnit.MILLISECONDS
                    );
                }
            }

            if (manualApplied && gain != null) {

                int requestedGain =
                        Math.max(
                                gain.getMinGain(),
                                Math.min(
                                        gain.getMaxGain(),
                                        CAMERA_GAIN
                                )
                        );

                boolean gainApplied =
                        gain.setGain(requestedGain);

                exposureStatus = gainApplied
                        ? "Manual exposure and gain"
                        : "Manual exposure; gain rejected";

            } else {

                exposureStatus = manualApplied
                        ? "Manual exposure"
                        : "Manual exposure unavailable";
            }

        } catch (RuntimeException e) {

            // Do not crash the OpMode if the webcam
            // does not support a camera control.

            exposureStatus =
                    "Exposure error: " + e.getMessage();

        } finally {

            // Avoid repeatedly attempting camera
            // configuration inside the robot loop.

            exposureConfigured = true;
        }
    }

    /**
     * Call during INIT to apply new exposure settings
     * from FTControl Panels.
     */
    public void reconfigureExposure() {

        exposureConfigured = false;
        configureExposure();
    }

    // ==========================================
    // UPDATE / FRAME PROCESSING
    // ==========================================

    /**
     * Call once per robot loop if possible.
     *
     * Targeting methods also call this automatically,
     * so existing code does not require modification.
     */
    public void update() {

        ensureInitialized();

        if (visionPortal.getCameraState()
                != VisionPortal.CameraState.STREAMING) {

            clearCache();
            return;
        }

        // Configure camera controls only once.
        if (!exposureConfigured) {
            configureExposure();
        }

        // Apply live decimation changes from Panels.
        if (Float.isFinite(DECIMATION)
                && DECIMATION > 0
                && appliedDecimation != DECIMATION) {

            aprilTag.setDecimation(DECIMATION);
            appliedDecimation = DECIMATION;
        }

        // Returns null if no new frame is available.
        // Returns an empty list if a new frame has
        // been processed but contains no detections.

        List<AprilTagDetection> fresh =
                aprilTag.getFreshDetections();

        long now = System.nanoTime();

        if (fresh != null) {

            processedFrameCount++;

            if (fresh.isEmpty()) {

                clearCache();
                return;
            }

            lastFrameTime =
                    fresh.get(0).frameAcquisitionNanoTime;

            double frameAgeMs =
                    (now - lastFrameTime) / 1_000_000.0;

            if (frameAgeMs < 0
                    || frameAgeMs > MAX_FRAME_AGE_MS) {

                clearCache();
                return;
            }

            processFrame(fresh);
        }

        // Never continue aiming at an old frame.
        if (lastFrameTime != 0) {

            double frameAgeMs =
                    (now - lastFrameTime) / 1_000_000.0;

            if (frameAgeMs > MAX_FRAME_AGE_MS) {
                clearCache();
            }
        }
    }

    /**
     * Processes each new frame only once.
     *
     * All subsequent targeting calls reuse the
     * cached results until a new frame arrives.
     */
    private void processFrame(
            List<AprilTagDetection> detections
    ) {

        long startTime = System.nanoTime();

        cachedDetections = detections;

        List<AprilTagClusterDetection> clusters =
                new ArrayList<>(detections.size());

        clearTargets();

        double bestRedTx =
                Double.POSITIVE_INFINITY;

        double bestBlueTx =
                Double.POSITIVE_INFINITY;

        for (AprilTagDetection detection : detections) {

            if (!(detection
                    instanceof AprilTagClusterDetection)) {

                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detection;

            if (cluster.ftcPose == null) {
                continue;
            }

            clusters.add(cluster);

            TargetGroup group =
                    getTargetGroup(cluster);

            if (group == null) {
                continue;
            }

            if (!isValidClusterPose(cluster)) {
                continue;
            }

            double absoluteTx =
                    Math.abs(getClusterTx(cluster));

            if (!Double.isFinite(absoluteTx)) {
                continue;
            }

            // Cache best detection for this group,
            // regardless of whether it is scorable.

            AprilTagClusterDetection previous =
                    groupTargets[group.ordinal()];

            if (previous == null ||
                    absoluteTx <
                            Math.abs(getClusterTx(previous))) {

                groupTargets[group.ordinal()] = cluster;
            }

            // Only upright/scorable clusters can
            // become the selected alliance target.

            if (!passesOrientationChecks(cluster)) {
                continue;
            }

            if (group.alliance == Alliance.RED) {

                if (absoluteTx < bestRedTx) {

                    bestRedTx = absoluteTx;
                    bestRedCluster = cluster;
                }

            } else if (group.alliance == Alliance.BLUE) {

                if (absoluteTx < bestBlueTx) {

                    bestBlueTx = absoluteTx;
                    bestBlueCluster = cluster;
                }
            }
        }

        cachedClusters = clusters;

        lastProcessingTimeMs =
                (System.nanoTime() - startTime)
                        / 1_000_000.0;
    }

    private void clearTargets() {

        bestRedCluster = null;
        bestBlueCluster = null;

        for (int i = 0; i < groupTargets.length; i++) {
            groupTargets[i] = null;
        }
    }

    private void clearCache() {

        cachedDetections = Collections.emptyList();
        cachedClusters = Collections.emptyList();

        lastFrameTime = 0;

        clearTargets();
    }

    // ==========================================
    // CACHED DETECTIONS
    // ==========================================

    public List<AprilTagDetection> getDetections() {

        update();

        return cachedDetections;
    }

    public List<AprilTagClusterDetection>
    getClusterDetections() {

        update();

        return cachedClusters;
    }

    // ==========================================
    // CLUSTER IDENTIFICATION
    // ==========================================

    public String getClusterName(
            AprilTagClusterDetection cluster
    ) {

        if (cluster == null || cluster.metadata == null) {
            return "";
        }

        return cluster.metadata.name == null
                ? ""
                : cluster.metadata.name;
    }

    public TargetGroup getTargetGroup(
            AprilTagClusterDetection cluster
    ) {

        String name = getClusterName(cluster)
                .trim()
                .toUpperCase(Locale.ROOT)
                .replace('_', ' ');

        for (TargetGroup group : TARGET_GROUPS) {

            if (group.clusterName.equals(name)) {
                return group;
            }
        }

        return null;
    }

    // ==========================================
    // ANGLE CONVERSIONS
    // ==========================================

    public double getClusterTx(
            AprilTagClusterDetection cluster
    ) {

        return AngleUnit.normalizeDegrees(
                TX_SIGN * cluster.ftcPose.bearing
                        + TX_OFFSET_DEG
        );
    }

    public double getClusterTy(
            AprilTagClusterDetection cluster
    ) {

        return cluster.ftcPose.elevation
                + TY_OFFSET_DEG;
    }

    public double getClusterPitch(
            AprilTagClusterDetection cluster
    ) {

        return AngleUnit.normalizeDegrees(
                cluster.ftcPose.pitch
                        + PITCH_OFFSET_DEG
        );
    }

    public double getClusterRoll(
            AprilTagClusterDetection cluster
    ) {

        return AngleUnit.normalizeDegrees(
                cluster.ftcPose.roll
                        + ROLL_OFFSET_DEG
        );
    }

    // ==========================================
    // CLUSTER QUALITY
    // ==========================================

    private boolean isValidClusterPose(
            AprilTagClusterDetection cluster
    ) {

        if (cluster == null || cluster.ftcPose == null) {
            return false;
        }

        if (!Double.isFinite(cluster.ftcPose.bearing)) {
            return false;
        }

        if (!Double.isFinite(cluster.ftcPose.range)
                || cluster.ftcPose.range <= 0.0) {

            return false;
        }

        return cluster.percentClusterFound
                >= MIN_CLUSTER_PERCENT;
    }

    // ==========================================
    // HIVE ORIENTATION
    // ==========================================

    private boolean passesOrientationChecks(
            AprilTagClusterDetection cluster
    ) {

        if (useRollCheck) {

            double roll =
                    Math.abs(getClusterRoll(cluster));

            if (!Double.isFinite(roll)
                    || roll >= TILT_UP_MAX_ROLL_DEG) {

                return false;
            }
        }

        if (usePitchCheck) {

            double pitch =
                    Math.abs(getClusterPitch(cluster));

            if (!Double.isFinite(pitch)
                    || pitch < TILT_UP_MIN_PITCH_DEG) {

                return false;
            }
        }

        if (useYCheck) {

            double ty = getClusterTy(cluster);

            if (!Double.isFinite(ty)
                    || ty > TILT_UP_MAX_TY_DEG) {

                return false;
            }
        }

        return true;
    }

    public boolean isClusterTiltedUp(
            AprilTagClusterDetection cluster
    ) {

        return isValidClusterPose(cluster)
                && getTargetGroup(cluster) != null
                && passesOrientationChecks(cluster);
    }

    public boolean isAllianceHiveTiltedUp(
            Alliance alliance
    ) {

        return getBestAllianceHiveCluster(alliance)
                != null;
    }

    // ==========================================
    // CACHED TARGET SELECTION
    // ==========================================

    public AprilTagClusterDetection getHiveCluster(
            TargetGroup group
    ) {

        update();

        if (group == null) {
            return null;
        }

        return groupTargets[group.ordinal()];
    }

    public AprilTagClusterDetection
    getBestAllianceHiveCluster(Alliance alliance) {

        update();

        if (alliance == Alliance.RED) {
            return bestRedCluster;
        }

        if (alliance == Alliance.BLUE) {
            return bestBlueCluster;
        }

        return null;
    }

    // ==========================================
    // HIVE CENTER AIMING
    // ==========================================

    public Double getHiveCenterTx(
            TargetGroup group
    ) {

        AprilTagClusterDetection cluster =
                getHiveCluster(group);

        return cluster == null
                ? null
                : getClusterTx(cluster);
    }

    public Double getAllianceHiveCenterTx(
            Alliance alliance
    ) {

        AprilTagClusterDetection cluster =
                getBestAllianceHiveCluster(alliance);

        return cluster == null
                ? null
                : getClusterTx(cluster);
    }

    public Double getAllianceHiveCenterTy(
            Alliance alliance
    ) {

        AprilTagClusterDetection cluster =
                getBestAllianceHiveCluster(alliance);

        return cluster == null
                ? null
                : getClusterTy(cluster);
    }

    public boolean isAimedAtAllianceHiveCenter(
            Alliance alliance,
            double toleranceDegrees
    ) {

        Double centerTx =
                getAllianceHiveCenterTx(alliance);

        return centerTx != null
                && Math.abs(centerTx) <= toleranceDegrees;
    }

    // ==========================================
    // DISTANCE MEASUREMENTS
    // ==========================================

    public Double getAllianceHiveRangeMeters(
            Alliance alliance
    ) {

        AprilTagClusterDetection cluster =
                getBestAllianceHiveCluster(alliance);

        return cluster == null
                ? null
                : cluster.ftcPose.range;
    }

    public Double getAllianceHivePlanarDistanceMeters(
            Alliance alliance
    ) {

        AprilTagClusterDetection cluster =
                getBestAllianceHiveCluster(alliance);

        if (cluster == null) {
            return null;
        }

        return Math.hypot(
                cluster.ftcPose.x,
                cluster.ftcPose.y
        );
    }

    public Double getAllianceHiveHeightMeters(
            Alliance alliance
    ) {

        AprilTagClusterDetection cluster =
                getBestAllianceHiveCluster(alliance);

        return cluster == null
                ? null
                : cluster.ftcPose.z;
    }

    // ==========================================
    // TARGET INFORMATION
    // ==========================================

    public String getAllianceHiveTargetName(
            Alliance alliance
    ) {

        AprilTagClusterDetection cluster =
                getBestAllianceHiveCluster(alliance);

        return cluster == null
                ? null
                : getClusterName(cluster);
    }

    public Double getAllianceHiveClusterPercent(
            Alliance alliance
    ) {

        AprilTagClusterDetection cluster =
                getBestAllianceHiveCluster(alliance);

        return cluster == null
                ? null
                : (double) cluster.percentClusterFound;
    }

    // ==========================================
    // PERFORMANCE METRICS
    // ==========================================

    /**
     * Age of the current target frame.
     *
     * Returns -1 when no valid frame is cached.
     */
    public double getFrameAgeMs() {

        update();

        if (lastFrameTime == 0) {
            return -1.0;
        }

        return (System.nanoTime() - lastFrameTime)
                / 1_000_000.0;
    }

    /**
     * Time spent processing the Java target cache.
     *
     * This does not include native AprilTag detection.
     */
    public double getProcessingTimeMs() {

        return lastProcessingTimeMs;
    }

    public long getProcessedFrameCount() {

        return processedFrameCount;
    }

    public int getClusterCount() {

        update();

        return cachedClusters.size();
    }

    // ==========================================
    // CAMERA MANAGEMENT
    // ==========================================

    public void setDecimation(float decimation) {

        ensureInitialized();

        if (!Float.isFinite(decimation)
                || decimation <= 0) {

            return;
        }

        DECIMATION = decimation;

        aprilTag.setDecimation(decimation);

        appliedDecimation = decimation;
    }

    public void stopStreaming() {

        if (visionPortal != null) {
            visionPortal.stopStreaming();
        }

        clearCache();
    }

    public void resumeStreaming() {

        ensureInitialized();

        clearCache();

        exposureConfigured = false;

        visionPortal.resumeStreaming();
    }

    /**
     * Temporarily disable AprilTag processing.
     *
     * Useful when vision is not needed during
     * portions of autonomous or TeleOp.
     */
    public void setVisionEnabled(boolean enabled) {

        ensureInitialized();

        visionPortal.setProcessorEnabled(
                aprilTag,
                enabled
        );

        clearCache();
    }

    public void close() {

        if (visionPortal != null) {
            visionPortal.close();
        }

        visionPortal = null;
        aprilTag = null;

        isInitialized = false;
        exposureConfigured = false;

        appliedDecimation = -1.0f;

        processedFrameCount = 0;
        lastProcessingTimeMs = 0.0;

        exposureStatus = "Closed";

        clearCache();
    }
}
