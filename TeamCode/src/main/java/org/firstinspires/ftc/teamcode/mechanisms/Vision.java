
package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.data.Alliance;

import java.util.Map;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

@Configurable
public class Vision implements Mechanism {

    private Limelight3A limelight;
    private boolean isInitialized = false;

    // =================================================
    // DEBUG CONFIGURATION
    // =================================================

    public static boolean debugLogEnabled = false;

    // =================================================
    // LIMELIGHT MOUNTING GEOMETRY
    // =================================================

    public static double CAMERA_PITCH_DEG = 34.0;
    public static double CAMERA_HEIGHT_INCHES = 13.0;
    public static double CAMERA_FORWARD_OFFSET_INCHES = 4.5;

    // =================================================
    // SHOOTING RPM PRESETS
    //
    // Favor close-range shooting.
    // Never exceed the absolute RPM limits.
    // =================================================

    private static final double MIN_RPM = 2150.0;
    private static final double MAX_RPM = 2550.0;

    public static double CLOSE_RPM = 2150.0;
    public static double MEDIUM_CLOSE_RPM = 2200.0;
    public static double MEDIUM_RPM = 2250.0;
    public static double LONG_RPM = 2375.0;
    public static double FAR_RPM = 2450.0;
    public static double REALLY_FAR_RPM = 2525.0;

    // =================================================
    // DISTANCE THRESHOLDS
    //
    // Based on empirical Vision readings from field
    // testing, not physical tape-measured distances.
    // =================================================

    public static double MEDIUM_CLOSE_DISTANCE = 69.0;
    public static double MEDIUM_DISTANCE = 74.0;
    public static double LONG_DISTANCE = 79.0;
    public static double FAR_DISTANCE = 83.0;
    public static double REALLY_FAR_DISTANCE = 87.0;


    // =================================================
    // DISTANCE VALIDATION
    // =================================================

    public static double MIN_VALID_DISTANCE = 20.0;
    public static double MAX_VALID_DISTANCE = 110.0;

    // The 500 ms setting worked during field testing.
    public static long MAX_RESULT_AGE_MS = 500;

    // =================================================
    // STABILITY SETTINGS
    // =================================================

    // Distance smoothing.
    // Lower = smoother but slower.
    // Higher = faster but noisier.
    public static double DISTANCE_FILTER_ALPHA = 0.20;

    // Additional distance required to change presets.
    public static double DISTANCE_HYSTERESIS = 3.0;

    // New preset must remain consistent before adoption.
    public static long RPM_CONFIRMATION_MS = 300;

    // Brief target loss does not immediately change RPM.
    public static long TARGET_LOSS_TIMEOUT_MS = 500;

    // Distance calculations run at approximately 20 Hz.
    // Telemetry is refreshed independently.
    public static long DISTANCE_UPDATE_INTERVAL_MS = 50;

    // =================================================
    // DISTANCE AND RPM STATE
    // =================================================

    private double rawDistance = Double.NaN;
    private double filteredDistance = Double.NaN;
    private double proposedRPM = MIN_RPM;

    private long lastDistanceUpdateMs = 0;
    private long lastValidDistanceMs = 0;

    private TargetGroup lastDistanceGroup = null;
    private Alliance lastAlliance = null;

    private int currentPreset = 0;
    private int pendingPreset = 0;
    private long pendingPresetSinceMs = 0;

    private String targetStatus = "NO TARGET";

    // =================================================
    // TUNABLE TILT DETECTION
    // Original settings preserved.
    // =================================================

    public static boolean usePitchCheck = true;
    public static boolean useYCheck = false;

    public static double TILT_UP_MIN_PITCH_DEG = 3.0;
    public static double TILT_UP_MAX_TY_DEG = 15.0;

    // =================================================
    // HIVE TARGET GROUPS
    //
    // Horizontal offsets from Hive centerline in meters.
    // =================================================

    public enum TargetGroup {

        RED_SCORING(Alliance.RED, Map.of(
                30, -0.1778,
                31, -0.06985,
                32,  0.06985,
                33,  0.1778
        )),

        RED_AUDIENCE(Alliance.RED, Map.of(
                34, -0.1778,
                35, -0.06985,
                36,  0.06985,
                37,  0.1778
        )),

        BLUE_AUDIENCE(Alliance.BLUE, Map.of(
                38, -0.1778,
                39, -0.06985,
                40,  0.06985,
                41,  0.1778
        )),

        BLUE_SCORING(Alliance.BLUE, Map.of(
                42, -0.1778,
                43, -0.06985,
                44,  0.06985,
                45,  0.1778
        ));

        public final Alliance alliance;

        public final Map<Integer, Double>
                tagCenterOffsetsMeters;

        TargetGroup(
                Alliance alliance,
                Map<Integer, Double> tagCenterOffsetsMeters
        ) {
            this.alliance = alliance;
            this.tagCenterOffsetsMeters =
                    tagCenterOffsetsMeters;
        }
    }

    public Vision() {
    }

    // =================================================
    // INITIALIZATION
    // =================================================

    private void ensureInitialized() {

        if (!isInitialized) {

            limelight = RobotController.hardwareMap().get(
                    Limelight3A.class,
                    "limelight"
            );

            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(0);
            limelight.start();

            isInitialized = true;
        }
    }

    // =================================================
    // HIVE TILT DETECTION
    // Original functionality preserved.
    // =================================================

    public boolean isAllianceHiveTiltedUp(
            Alliance alliance
    ) {

        ensureInitialized();

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return false;
        }

        boolean verifyPitch = usePitchCheck;
        boolean verifyY = useYCheck;

        for (LLResultTypes.FiducialResult fiducial :
                result.getFiducialResults()) {

            int id = fiducial.getFiducialId();

            if (!isTagInAlliance(id, alliance)) {
                continue;
            }

            boolean pitchPassed = true;
            boolean yPassed = true;

            // Evaluate target pitch if enabled.
            if (verifyPitch) {

                Pose3D targetPose =
                        fiducial.getTargetPoseRobotSpace();

                if (targetPose != null &&
                        targetPose.getOrientation() != null) {

                    YawPitchRollAngles orientation =
                            targetPose.getOrientation();

                    double pitch = Math.abs(
                            orientation.getPitch(
                                    AngleUnit.DEGREES
                            )
                    );

                    pitchPassed =
                            pitch >= TILT_UP_MIN_PITCH_DEG;

                } else {

                    pitchPassed = false;
                }
            }

            // Evaluate target Ty if enabled.
            if (verifyY) {

                double tagTy =
                        fiducial.getTargetYDegrees();

                yPassed =
                        tagTy <= TILT_UP_MAX_TY_DEG;
            }

            if (pitchPassed && yPassed) {
                return true;
            }
        }

        return false;
    }

    // =================================================
    // HIVE CENTER AIMING
    // Original aiming calculation preserved.
    // =================================================

    public Double getHiveCenterTx(TargetGroup group) {

        ensureInitialized();

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return null;
        }

        double sumCenterTx = 0.0;
        int count = 0;

        for (LLResultTypes.FiducialResult fiducial :
                result.getFiducialResults()) {

            int id = fiducial.getFiducialId();

            Double offsetFromCenterMeters =
                    group.tagCenterOffsetsMeters.get(id);

            if (offsetFromCenterMeters == null) {
                continue;
            }

            double tagTx =
                    fiducial.getTargetXDegrees();

            Pose3D targetPose =
                    fiducial.getTargetPoseRobotSpace();

            double estimatedCenterTx = tagTx;

            if (targetPose != null &&
                    targetPose.getPosition() != null) {

                Position posMeters =
                        targetPose.getPosition()
                                .toUnit(DistanceUnit.METER);

                double planarDistMeters =
                        Math.hypot(
                                posMeters.x,
                                posMeters.y
                        );

                if (planarDistMeters > 0.1) {

                    double angularCorrectionDeg =
                            Math.toDegrees(
                                    Math.atan2(
                                            offsetFromCenterMeters,
                                            planarDistMeters
                                    )
                            );

                    estimatedCenterTx =
                            tagTx - angularCorrectionDeg;
                }
            }

            sumCenterTx += estimatedCenterTx;
            count++;
        }

        return count > 0
                ? sumCenterTx / count
                : null;
    }

    // =================================================
    // ALLIANCE HIVE SELECTION
    // =================================================

    public Double getAllianceHiveCenterTx(
            Alliance alliance
    ) {

        // Never carry RPM estimates across alliance
        // changes.
        if (alliance != lastAlliance) {

            resetDistanceEstimate();
            lastAlliance = alliance;
        }

        if (!isAllianceHiveTiltedUp(alliance)) {

            handleInvalidDistance("NO ACTIVE HIVE");

            return null;
        }

        Double bestTx = null;
        TargetGroup bestGroup = null;

        for (TargetGroup group : TargetGroup.values()) {

            if (group.alliance == alliance) {

                Double groupTx = getHiveCenterTx(group);

                if (groupTx != null &&
                        (bestTx == null ||
                                Math.abs(groupTx) <
                                        Math.abs(bestTx))) {

                    bestTx = groupTx;
                    bestGroup = group;
                }
            }
        }

        // Calculate distance and proposed RPM
        // independently of whether telemetry is enabled.
        if (bestGroup != null) {

            updateHiveCenterDistance(bestGroup);

        } else {

            handleInvalidDistance("NO MATCHING HIVE");
        }

        return bestTx;
    }

    // =================================================
    // CAMERA-SPACE HIVE CENTER DISTANCE
    // =================================================

    private void updateHiveCenterDistance(
            TargetGroup group
    ) {

        long now = nowMs();

        LLResult result = limelight.getLatestResult();

        // Validate the result before using a cached
        // distance estimate.
        if (result == null) {

            handleInvalidDistance("NO RESULT");
            return;
        }

        if (!result.isValid()) {

            handleInvalidDistance("INVALID RESULT");
            return;
        }

        if (result.getStaleness() >
                MAX_RESULT_AGE_MS) {

            handleInvalidDistance("STALE RESULT");
            return;
        }

        // Reset to the close-range preset if a different
        // Hive is selected.
        if (group != lastDistanceGroup) {

            resetDistanceEstimate();
        }

        // Limit calculation frequency, but continue
        // logging telemetry every time this is called.
        if (group == lastDistanceGroup &&
                Double.isFinite(rawDistance) &&
                now - lastDistanceUpdateMs <
                        Math.max(
                                0L,
                                DISTANCE_UPDATE_INTERVAL_MS
                        )) {

            logDistanceTelemetry();
            return;
        }

        lastDistanceUpdateMs = now;

        double pitchRadians =
                Math.toRadians(CAMERA_PITCH_DEG);

        double cosPitch = Math.cos(pitchRadians);
        double sinPitch = Math.sin(pitchRadians);

        double sumForward = 0.0;
        double sumLateral = 0.0;

        int count = 0;

        for (LLResultTypes.FiducialResult fiducial :
                result.getFiducialResults()) {

            Double offsetFromCenterMeters =
                    group.tagCenterOffsetsMeters.get(
                            fiducial.getFiducialId()
                    );

            if (offsetFromCenterMeters == null) {
                continue;
            }

            Pose3D cameraPose =
                    fiducial.getTargetPoseCameraSpace();

            if (cameraPose == null ||
                    cameraPose.getPosition() == null) {

                continue;
            }

            Position pos =
                    cameraPose.getPosition()
                            .toUnit(DistanceUnit.INCH);

            if (!Double.isFinite(pos.x) ||
                    !Double.isFinite(pos.y) ||
                    !Double.isFinite(pos.z) ||
                    pos.z <= 0.0) {

                continue;
            }

            // Correct for upward camera pitch.
            double forward =
                    pos.z * cosPitch
                            + pos.y * sinPitch;

            if (!Double.isFinite(forward) ||
                    forward <= 0.0) {

                continue;
            }

            // Correct the reference point from the
            // camera lens to the launcher.
            forward += CAMERA_FORWARD_OFFSET_INCHES;

            // Approximate the Hive centerline.
            double lateral =
                    pos.x
                            - offsetFromCenterMeters / 0.0254;

            if (!Double.isFinite(forward) ||
                    !Double.isFinite(lateral)) {

                continue;
            }

            sumForward += forward;
            sumLateral += lateral;

            count++;
        }

        if (count == 0) {

            handleInvalidDistance("NO VALID POSES");
            return;
        }

        double measuredDistance = Math.hypot(
                sumForward / count,
                sumLateral / count
        );

        // Reject bad measurements BEFORE filtering.
        if (!isValidDistance(measuredDistance)) {

            handleInvalidDistance("DISTANCE REJECTED");
            return;
        }

        rawDistance = measuredDistance;

        // Initialize the filter when acquiring a target.
        if (!Double.isFinite(filteredDistance) ||
                group != lastDistanceGroup) {

            filteredDistance = rawDistance;

        } else {

            double alpha = DISTANCE_FILTER_ALPHA;

            if (!Double.isFinite(alpha)) {
                alpha = 0.20;
            }

            alpha = Math.max(
                    0.0,
                    Math.min(1.0, alpha)
            );

            // If processing interval is disabled,
            // preserve approximately the same filtering
            // time scale using elapsed time.
            double intervalMs = Math.max(
                    1.0,
                    DISTANCE_UPDATE_INTERVAL_MS
            );

            if (DISTANCE_UPDATE_INTERVAL_MS <= 0 &&
                    lastValidDistanceMs != 0) {

                intervalMs = Math.max(
                        0.0,
                        Math.min(
                                100.0,
                                now - lastValidDistanceMs
                        )
                );

                alpha = 1.0 - Math.pow(
                        1.0 - alpha,
                        intervalMs / 50.0
                );
            }

            filteredDistance += alpha *
                    (rawDistance - filteredDistance);
        }

        lastDistanceGroup = group;
        lastValidDistanceMs = now;
        targetStatus = group.name();

        // Select a stable RPM preset.
        updateProposedRPM(filteredDistance, now);

        logDistanceTelemetry();
    }

    // =================================================
    // DISTANCE VALIDATION
    // =================================================

    private boolean isValidDistance(double distance) {

        if (!Double.isFinite(MIN_VALID_DISTANCE) ||
                !Double.isFinite(MAX_VALID_DISTANCE) ||
                MIN_VALID_DISTANCE <= 0.0 ||
                MAX_VALID_DISTANCE <= MIN_VALID_DISTANCE) {

            return false;
        }

        return Double.isFinite(distance)
                && distance >= MIN_VALID_DISTANCE
                && distance <= MAX_VALID_DISTANCE;
    }

    // =================================================
    // ADAPTIVE RPM PRESET SELECTION
    //
    // Only five possible RPM presets.
    // Uses hysteresis and sustained confirmation.
    // =================================================

    private void updateProposedRPM(
            double distance,
            long now
    ) {

        if (!isValidDistance(distance)) {

            handleInvalidDistance(
                    "INVALID FILTERED DISTANCE"
            );

            return;
        }

        double[] thresholds = {
                MEDIUM_CLOSE_DISTANCE,
                MEDIUM_DISTANCE,
                LONG_DISTANCE,
                FAR_DISTANCE,
                REALLY_FAR_DISTANCE
        };

        double[] speeds = {
                CLOSE_RPM,
                MEDIUM_CLOSE_RPM,
                MEDIUM_RPM,
                LONG_RPM,
                FAR_RPM,
                REALLY_FAR_RPM
        };

        // Validate live Panels configuration.
        if (!isValidPresetConfiguration(
                thresholds,
                speeds
        )) {

            currentPreset = 0;
            pendingPreset = 0;
            pendingPresetSinceMs = 0;

            proposedRPM = MIN_RPM;
            targetStatus = "CHECK RPM CONFIG";

            return;
        }

        double hysteresis = DISTANCE_HYSTERESIS;

        if (!Double.isFinite(hysteresis)) {
            hysteresis = 3.0;
        }

        hysteresis = Math.max(0.0, hysteresis);

        int desiredPreset = currentPreset;

        // ---------------------------------------------
        // Increase RPM only after moving sufficiently
        // farther from the target.
        // ---------------------------------------------

        while (desiredPreset < thresholds.length &&
                distance >=
                        thresholds[desiredPreset]
                                + hysteresis) {

            desiredPreset++;
        }

        // ---------------------------------------------
        // Decrease RPM only after moving sufficiently
        // closer to the target.
        // ---------------------------------------------

        while (desiredPreset > 0 &&
                distance <
                        thresholds[desiredPreset - 1]
                                - hysteresis) {

            desiredPreset--;
        }

        // ---------------------------------------------
        // Confirmation timer
        // ---------------------------------------------

        if (desiredPreset == currentPreset) {

            // Cancel a pending change if the distance
            // returns to the current shooting range.
            pendingPreset = currentPreset;
            pendingPresetSinceMs = 0;

        } else {

            if (desiredPreset != pendingPreset ||
                    pendingPresetSinceMs == 0) {

                pendingPreset = desiredPreset;
                pendingPresetSinceMs = now;
            }

            if (now - pendingPresetSinceMs >=
                    Math.max(0L, RPM_CONFIRMATION_MS)) {

                currentPreset = pendingPreset;
                pendingPresetSinceMs = 0;
            }
        }

        // Select one of the five configured RPM values.
        proposedRPM = clampRPM(
                speeds[currentPreset]
        );
    }

    // =================================================
    // RPM CONFIGURATION VALIDATION
    // =================================================

    private boolean isValidPresetConfiguration(
            double[] thresholds,
            double[] speeds
    ) {

        for (int i = 0; i < thresholds.length; i++) {

            if (!Double.isFinite(thresholds[i]) ||
                    thresholds[i] <= 0.0) {

                return false;
            }

            if (i > 0 &&
                    thresholds[i] <= thresholds[i - 1]) {

                return false;
            }
        }

        for (int i = 0; i < speeds.length; i++) {

            if (!Double.isFinite(speeds[i])) {
                return false;
            }

            if (i > 0 &&
                    speeds[i] < speeds[i - 1]) {

                return false;
            }
        }

        return true;
    }

    // =================================================
    // HARD RPM LIMITS
    // =================================================

    private double clampRPM(double rpm) {

        if (!Double.isFinite(rpm)) {
            return MIN_RPM;
        }

        return Math.max(
                MIN_RPM,
                Math.min(MAX_RPM, rpm)
        );
    }

    // =================================================
    // INVALID DISTANCE / TARGET LOSS
    //
    // Brief target loss: retain current RPM.
    // Sustained target loss: default to 2150 RPM.
    // =================================================

    private void handleInvalidDistance(String reason) {

        long now = nowMs();

        rawDistance = Double.NaN;

        // Invalid measurements must not count toward
        // confirmation of a new RPM preset.
        pendingPreset = currentPreset;
        pendingPresetSinceMs = 0;

        boolean gracePeriodExpired =
                lastValidDistanceMs == 0
                        || now - lastValidDistanceMs >=
                        Math.max(
                                0L,
                                TARGET_LOSS_TIMEOUT_MS
                        );

        if (gracePeriodExpired) {

            resetDistanceEstimate();

            targetStatus = reason;

        } else {

            // Retain the last valid RPM during a brief
            // interruption in tag detection.
            targetStatus = reason + " / HOLD";

            proposedRPM = clampRPM(proposedRPM);
        }

        logDistanceTelemetry();
    }

    // =================================================
    // RESET DISTANCE AND RPM STATE
    // =================================================

    private void resetDistanceEstimate() {

        rawDistance = Double.NaN;
        filteredDistance = Double.NaN;

        currentPreset = 0;
        pendingPreset = 0;

        pendingPresetSinceMs = 0;
        lastDistanceUpdateMs = 0;
        lastValidDistanceMs = 0;

        lastDistanceGroup = null;

        // Always return to the known close-range speed.
        proposedRPM = MIN_RPM;
        targetStatus = "NO TARGET";
    }

    // =================================================
    // TELEMETRY
    //
    // Exactly four Vision telemetry values.
    // =================================================

    private void logDistanceTelemetry() {

        if (!debugLogEnabled) {
            return;
        }

        Telemetry.log(
                "Vision/Target",
                targetStatus
        );

        Telemetry.log(
                "Vision/Distance",
                Double.isFinite(rawDistance)
                        ? String.valueOf(
                        roundDistance(rawDistance)
                )
                        : "--"
        );

        Telemetry.log(
                "Vision/Filtered",
                Double.isFinite(filteredDistance)
                        ? String.valueOf(
                        roundDistance(filteredDistance)
                )
                        : "--"
        );

        Telemetry.log(
                "Vision/RPM",
                Math.round(clampRPM(proposedRPM))
        );
    }

    // =================================================
    // PUBLIC DISTANCE AND RPM GETTERS
    //
    // Available for future launcher integration.
    // =================================================

    public double getProposedRPM() {

        // Do not return a stale high RPM if this
        // mechanism has not received recent updates.
        if (lastValidDistanceMs == 0 ||
                nowMs() - lastValidDistanceMs >=
                        Math.max(
                                0L,
                                TARGET_LOSS_TIMEOUT_MS
                        )) {

            return MIN_RPM;
        }

        return clampRPM(proposedRPM);
    }

    public Double getRawDistanceInches() {

        return hasValidDistance()
                ? rawDistance
                : null;
    }

    public Double getFilteredDistanceInches() {

        return hasValidDistance()
                ? filteredDistance
                : null;
    }

    public boolean hasValidDistance() {

        return Double.isFinite(rawDistance)
                && Double.isFinite(filteredDistance)
                && lastValidDistanceMs != 0
                && nowMs() - lastValidDistanceMs <
                Math.max(
                        0L,
                        TARGET_LOSS_TIMEOUT_MS
                );
    }

    public TargetGroup getSelectedHiveGroup() {

        return hasValidDistance()
                ? lastDistanceGroup
                : null;
    }

    // =================================================
    // UTILITY METHODS
    // =================================================

    private static long nowMs() {

        return System.nanoTime() / 1_000_000L;
    }

    private static double roundDistance(double distance) {

        return Math.round(distance * 10.0) / 10.0;
    }

    // =================================================
    // ALLIANCE TAG VALIDATION
    // =================================================

    private boolean isTagInAlliance(
            int tagId,
            Alliance alliance
    ) {

        for (TargetGroup group : TargetGroup.values()) {

            if (group.alliance == alliance &&
                    group.tagCenterOffsetsMeters
                            .containsKey(tagId)) {

                return true;
            }
        }

        return false;
    }

    // =================================================
    // AIMING STATUS
    // Original functionality preserved.
    // =================================================

    public boolean isAimedAtAllianceHiveCenter(
            Alliance alliance,
            double toleranceDegrees
    ) {

        Double centerTx =
                getAllianceHiveCenterTx(alliance);

        return centerTx != null &&
                Math.abs(centerTx) <= toleranceDegrees;
    }
}
