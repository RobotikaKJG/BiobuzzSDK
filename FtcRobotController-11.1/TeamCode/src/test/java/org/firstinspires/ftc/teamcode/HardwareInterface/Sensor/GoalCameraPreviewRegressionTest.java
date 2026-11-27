package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

import java.util.Arrays;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Pure unconfirmed-preview checks, independent of FTC hardware and accepted shot observations. */
public final class GoalCameraPreviewRegressionTest {
    private static final double INCH = 0.0254;
    private static final double[] TAG_X = {-6.5, -2.75, 2.75, 6.5};

    public static void main(String[] args) {
        previewDoesNotConfirmMount();
        pitchAndYawTransformTheOpeningAroundPivot();
        offsetsAreMeasuredInTurretFrame();
        selectedClusterIsRequired();
        duplicateIdsDoNotBiasMean();
        invalidPosesDoNotHideLaterValidDuplicates();
        multipleTagsAverageConsistentOpenings();
        disagreementRetainsDiagnosticGeometry();
        exactConsensusBoundaryIsAccepted();
        missingAndInvalidMountsAreRejected();
        rowReferenceIgnoresOpeningPoseDisagreement();
        rowReferenceRemainsFixedWithOneMissingTag();
        rowReferenceDoesNotRequireEulerAngles();
        rowReferenceFiltersDuplicateAndInvalidCenters();
        rowReferenceFitsObliquePartialRows();
        rowReferenceRejectsScaleAndNonlinearOutliers();
        upwardCellPriorChecksAllThreeTagAxes();
        upwardCellFilterRetainsPhysicalOpeningSolutions();
        rejectedOpeningPosesKeepTranslationOnlyRowReference();
        rowAxisPreservesTagOrderAndAppliesCameraRotation();
        tiltedRowCanRetainItsCenterWithoutAnAxis();
        System.out.println("Goal camera preview regressions passed (21 checks)");
    }

    private static GoalCameraCalibration.Mount mount(double yaw, double forward, double left,
                                                    double pivotForward, double pivotLeft,
                                                    double pitch, double height) {
        return new GoalCameraCalibration.Mount(true, yaw, forward, left, pivotForward,
                pivotLeft, pitch, height);
    }

    private static GoalCameraCalibration.Mount simpleMount() {
        return mount(0, 0, 0, 0, 0, 0, 10);
    }

    /** Invert the known tag-to-opening translation for a tag with zero Euler rotation. */
    private static GoalCameraPreview.Target target(int id, double openingXIn, double openingYIn,
                                                  double openingZIn) {
        int index = (id - GoalVisionCalibration.FIRST_TAG_ID) % 4;
        return new GoalCameraPreview.Target(id, (openingXIn + TAG_X[index]) * INCH,
                (openingYIn + 7.1874) * INCH, (openingZIn - 5.622) * INCH, 0, 0, 0);
    }

    private static void previewDoesNotConfirmMount() {
        check(!GoalCameraCalibration.mountingConfirmed, "test starts with mount unconfirmed");
        check(GoalCameraCalibration.getConfirmedMount() == null, "automatic mount unavailable");
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(
                GoalCameraCalibration.getNumericalMount(), 34,
                Collections.singletonList(target(36, 0, 0, 40)));
        check(result.valid, "numerical mount available for preview before confirmation");
        check(!GoalCameraCalibration.mountingConfirmed
                && GoalCameraCalibration.getConfirmedMount() == null, "preview cannot confirm mount");
    }

    private static void pitchAndYawTransformTheOpeningAroundPivot() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(
                mount(90, 0, 0, 123, -456, 30, 10), 34,
                Collections.singletonList(target(34, 2, 0, 100)));
        check(result.valid, "pitched camera preview valid");
        double forward = 100 * Math.cos(Math.PI / 6);
        close(Math.hypot(forward, 2), result.horizontalRangeIn, "pivot translation excluded from range");
        close(60, result.openingHeightIn, "camera pitch and floor height applied");
        close(Math.toDegrees(Math.atan2(forward, 2)), result.bearingDeg, "camera yaw applies to bearing");
    }

    private static void offsetsAreMeasuredInTurretFrame() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(
                mount(90, 3, 4, -100, 100, 0, 10), 34,
                Collections.singletonList(target(34, 0, 0, 20)));
        close(Math.hypot(3, 24), result.horizontalRangeIn, "lens offset stays in turret frame");
        close(Math.toDegrees(Math.atan2(24, 3)), result.bearingDeg, "offset included in pivot bearing");
    }

    private static void selectedClusterIsRequired() {
        check(!GoalCameraPreview.evaluate(simpleMount(), 34,
                Collections.singletonList(target(30, 0, 0, 100))).valid, "other red goal excluded");
        check(!GoalCameraPreview.evaluate(simpleMount(), 35,
                Collections.singletonList(target(36, 0, 0, 100))).valid, "non-cluster first ID rejected");
    }

    private static void duplicateIdsDoNotBiasMean() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                target(34, 0, 0, 100), target(34, 20, 0, 100), target(35, 0, 0, 100)));
        check(result.valid && result.tagsUsed == 2, "only one valid pose per tag used");
        close(100, result.horizontalRangeIn, "duplicate outlier cannot bias target");
    }

    private static void invalidPosesDoNotHideLaterValidDuplicates() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                new GoalCameraPreview.Target(34, 0, 0, -1, 0, 0, 0),
                new GoalCameraPreview.Target(35, 0, 0, 1, Double.NaN, 0, 0),
                new GoalCameraPreview.Target(36, Double.NaN, 0, 1, 0, 0, 0),
                target(34, 0, 0, 100)));
        check(result.valid && result.tagsUsed == 1, "invalid poses skipped before deduplication");
        close(100, result.horizontalRangeIn, "later valid pose retained");
    }

    private static void multipleTagsAverageConsistentOpenings() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                target(34, -1, 0, 100), target(35, 1, 0, 100)));
        check(result.valid && result.tagsUsed == 2, "consistent cluster accepted");
        close(100, result.horizontalRangeIn, "opening mean computed");
        close(1, result.maxSeparationIn, "consensus diagnostic around mean");
    }

    private static void disagreementRetainsDiagnosticGeometry() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                target(34, -8, 0, 100), target(35, 8, 0, 100)));
        check(!result.valid && result.tagsUsed == 2, "inconsistent tags rejected");
        close(8, result.maxSeparationIn, "disagreement magnitude retained");
        close(100, result.horizontalRangeIn, "diagnostic range retained");
        close(10, result.openingHeightIn, "diagnostic height retained");
    }

    private static void exactConsensusBoundaryIsAccepted() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                target(34, 0, 0, 96), target(35, 0, 0, 104)));
        check(result.valid, "four-inch separation from mean accepted");
    }

    private static void missingAndInvalidMountsAreRejected() {
        check(!GoalCameraPreview.evaluate(null, 34, Collections.emptyList()).valid, "null mount rejected");
        check(!GoalCameraPreview.evaluate(mount(0, 0, 0, 0, 0, 90, 10), 34,
                Collections.singletonList(target(34, 0, 0, 100))).valid, "invalid pitch rejected");
        GoalCameraPreview.Result unavailable = GoalCameraPreview.Result.unavailable("Missing frame");
        check(!unavailable.valid && unavailable.tagsUsed == 0
                && Double.isNaN(unavailable.horizontalRangeIn), "unavailable geometry explicit");
        check(!unavailable.rowReferenceValid && Double.isNaN(unavailable.rowBearingDeg)
                        && Double.isNaN(unavailable.rowAxisDeg),
                "missing frame cannot create a row reference");
    }

    /** Known tag-centre row: centroid 10 inches camera-right and 40 inches forward. */
    private static GoalCameraPreview.Target rowTarget(int id, double roll) {
        int index = (id - GoalVisionCalibration.FIRST_TAG_ID) % 4;
        return new GoalCameraPreview.Target(id, (10 + TAG_X[index]) * INCH, 0, 40 * INCH,
                0, 0, roll);
    }

    private static void rowReferenceIgnoresOpeningPoseDisagreement() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                rowTarget(34, 0), rowTarget(35, 0), rowTarget(36, Math.PI), rowTarget(37, Math.PI)));
        check(!result.valid && result.maxSeparationIn > 4, "ambiguous opening poses remain rejected");
        check(result.rowReferenceValid, "stable complete tag-centre row still available");
        close(Math.toDegrees(Math.atan2(-10, 40)), result.rowBearingDeg,
                "reference bearing follows raw centroid rather than ambiguous opening");
        GoalCameraPreview.Result shiftedMount = GoalCameraPreview.evaluate(
                mount(90, 3, 4, 123, -456, 0, 10), 34, Arrays.asList(
                        rowTarget(34, 0), rowTarget(35, 0), rowTarget(36, Math.PI), rowTarget(37, Math.PI)));
        close(Math.toDegrees(Math.atan2(44, 13)), shiftedMount.rowBearingDeg,
                "row bearing includes camera yaw/offset but excludes localizer pivot offset");
    }

    private static void rowReferenceRemainsFixedWithOneMissingTag() {
        for (int missingId = 34; missingId <= 37; missingId++) {
            List<GoalCameraPreview.Target> targets = new ArrayList<>();
            for (int id = 34; id <= 37; id++) if (id != missingId) targets.add(rowTarget(id, 0));
            GoalCameraPreview.Result partial = GoalCameraPreview.evaluate(simpleMount(), 34, targets);
            check(partial.rowReferenceValid, "three tags retain the physical row reference");
            close(Math.toDegrees(Math.atan2(-10, 40)), partial.rowBearingDeg,
                    "occluding any one tag does not shift the movement reference");
        }
        GoalCameraPreview.Result twoTags = GoalCameraPreview.evaluate(simpleMount(), 34,
                Arrays.asList(rowTarget(34, 0), rowTarget(37, 0)));
        check(!twoTags.rowReferenceValid && Double.isNaN(twoTags.rowBearingDeg)
                        && Double.isNaN(twoTags.rowAxisDeg),
                "two tags cannot establish a checked row fit");
        GoalCameraPreview.Result wrongCluster = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                rowTarget(34, 0), rowTarget(35, 0), rowTarget(30, 0), rowTarget(31, 0)));
        check(!wrongCluster.rowReferenceValid, "other goal cannot complete the selected row");
    }

    private static void rowReferenceDoesNotRequireEulerAngles() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                rowTarget(34, Double.NaN), rowTarget(35, Double.NaN),
                rowTarget(36, Double.NaN), rowTarget(37, Double.NaN)));
        check(!result.valid && result.tagsUsed == 0, "unknown orientation still blocks opening geometry");
        check(result.rowReferenceValid, "finite complete centre row needs no Euler pose");
        close(Math.toDegrees(Math.atan2(-10, 40)), result.rowBearingDeg,
                "translation-only reference remains geometric");
    }

    private static void rowReferenceFiltersDuplicateAndInvalidCenters() {
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                rowTarget(34, 0), new GoalCameraPreview.Target(34, 100, 100, 100, 0, 0, 0),
                new GoalCameraPreview.Target(35, 0, 0, -1, 0, 0, 0), rowTarget(35, 0),
                new GoalCameraPreview.Target(36, Double.NaN, 0, 1, 0, 0, 0), rowTarget(36, 0),
                rowTarget(37, 0), rowTarget(30, 0)));
        check(result.rowReferenceValid, "one finite pose per selected tag forms the reference");
        close(Math.toDegrees(Math.atan2(-10, 40)), result.rowBearingDeg,
                "duplicates, invalid poses and other goals cannot bias the reference");
        GoalCameraPreview.Result zeroDepth = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                rowTarget(34, 0), rowTarget(35, 0), rowTarget(36, 0),
                new GoalCameraPreview.Target(37, 0, 0, 0, 0, 0, 0)));
        check(zeroDepth.rowReferenceValid, "three good centres remain usable beside invalid depth");
        close(Math.toDegrees(Math.atan2(-10, 40)), zeroDepth.rowBearingDeg,
                "invalid fourth centre does not bias the fitted reference");
        GoalCameraPreview.Result insufficient = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                rowTarget(34, 0), rowTarget(35, 0),
                new GoalCameraPreview.Target(36, 0, Double.NaN, 1, 0, 0, 0),
                new GoalCameraPreview.Target(37, 0, 0, 0, 0, 0, 0)));
        check(!insufficient.rowReferenceValid, "invalid centres cannot substitute for three valid tags");
    }

    private static void rowReferenceFitsObliquePartialRows() {
        List<GoalCameraPreview.Target> targets = new ArrayList<>();
        for (int index : new int[]{0, 2, 3}) {
            // A unit row direction with both lateral and depth components; centre remains (10,0,40).
            targets.add(new GoalCameraPreview.Target(34 + index,
                    (10 + 0.8 * TAG_X[index]) * INCH, 0,
                    (40 + 0.6 * TAG_X[index]) * INCH, 0, 0, Double.NaN));
        }
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, targets);
        check(result.rowReferenceValid, "oblique three-dimensional row accepted");
        close(Math.toDegrees(Math.atan2(-10, 40)), result.rowBearingDeg,
                "three-dimensional fit recovers the physical centre, not the visible-tag average");
    }

    private static void rowReferenceRejectsScaleAndNonlinearOutliers() {
        for (double scale : new double[]{0.5, 1.5}) {
            List<GoalCameraPreview.Target> targets = new ArrayList<>();
            for (int index = 0; index < 4; index++) {
                targets.add(new GoalCameraPreview.Target(34 + index,
                        (10 + scale * TAG_X[index]) * INCH, 0, 40 * INCH, 0, 0, 0));
            }
            check(!GoalCameraPreview.evaluate(simpleMount(), 34, targets).rowReferenceValid,
                    "implausible tag-row scale rejected");
        }
        GoalCameraPreview.Target tag36 = rowTarget(36, 0);
        GoalCameraPreview.Result outlier = GoalCameraPreview.evaluate(simpleMount(), 34, Arrays.asList(
                rowTarget(34, 0), rowTarget(35, 0),
                new GoalCameraPreview.Target(36, tag36.x, 0.080, tag36.z, 0, 0, 0), rowTarget(37, 0)));
        check(!outlier.rowReferenceValid, "tag centre more than two centimetres off its fitted row rejected");
    }

    private static void upwardCellPriorChecksAllThreeTagAxes() {
        GoalCameraCalibration.Mount pitched = mount(0, 0, 0, 0, 0, 45, 10);
        check(GoalVisionCalibration.isUpwardCellPose(pitched, 0, 0, Math.toRadians(15)),
                "upward floor at thirty degrees accepted");
        check(!GoalVisionCalibration.isUpwardCellPose(pitched, 0, 0, Math.toRadians(-15)),
                "opposite ambiguous rotation branch rejected");
        check(!GoalVisionCalibration.isUpwardCellPose(pitched, 0, 0, Math.toRadians(75)),
                "same normal tilt with upward tag Y is a downward CELL and rejected");
        check(!GoalVisionCalibration.isUpwardCellPose(pitched, Math.toRadians(20), 0, Math.toRadians(15)),
                "steeply tilted tag row rejected");
        check(!GoalVisionCalibration.isUpwardCellPose(null, 0, 0, 0), "missing mount rejected");
        check(!GoalVisionCalibration.isUpwardCellPose(mount(0, 0, 0, 0, 0, Double.NaN, 10), 0, 0, 0),
                "invalid mount rejected");
        check(!GoalVisionCalibration.isUpwardCellPose(pitched, 0, Double.NaN, 0),
                "invalid Euler orientation rejected");
    }

    private static void upwardCellFilterRetainsPhysicalOpeningSolutions() {
        GoalCameraCalibration.Mount pitched = mount(0, 0, 0, 0, 0, 45, 10);
        double good = Math.toRadians(15);
        GoalCameraPreview.Result expected = GoalCameraPreview.evaluate(pitched, 34, Arrays.asList(
                rowTarget(34, good), rowTarget(35, good), rowTarget(36, good), rowTarget(37, good)), true);
        check(expected.valid && expected.tagsUsed == 4, "all four physically consistent poses retained");
        java.util.List<GoalCameraPreview.Target> mixed = Arrays.asList(rowTarget(34, good),
                rowTarget(35, good), rowTarget(36, good), rowTarget(37, -good));
        GoalCameraPreview.Result filtered = GoalCameraPreview.evaluate(pitched, 34, mixed, true);
        check(filtered.valid && filtered.tagsUsed == 3, "only physically plausible opening poses used");
        close(expected.horizontalRangeIn, filtered.horizontalRangeIn, "bad branch cannot bias opening range");
        close(expected.openingHeightIn, filtered.openingHeightIn, "bad branch cannot bias opening height");
        close(expected.bearingDeg, filtered.bearingDeg, "bad branch cannot bias opening aim");
        GoalCameraPreview.Result generic = GoalCameraPreview.evaluate(pitched, 34, mixed);
        check(generic.tagsUsed == 4, "three-argument preview preserves generic pose semantics");
        check(Math.abs(generic.horizontalRangeIn - expected.horizontalRangeIn) > 0.1,
                "physical prior removes a measurable incorrect-branch bias");
    }

    private static void rejectedOpeningPosesKeepTranslationOnlyRowReference() {
        GoalCameraCalibration.Mount pitched = mount(0, 0, 0, 0, 0, 45, 10);
        double wrong = Math.toRadians(75);
        java.util.List<GoalCameraPreview.Target> targets = Arrays.asList(rowTarget(34, wrong),
                rowTarget(35, wrong), rowTarget(36, wrong), rowTarget(37, wrong));
        GoalCameraPreview.Result filtered = GoalCameraPreview.evaluate(pitched, 34, targets, true);
        check(!filtered.valid && filtered.tagsUsed == 0, "no upward pose cannot establish opening geometry");
        check(filtered.rowReferenceValid && Double.isFinite(filtered.rowBearingDeg),
                "centre translations still support movement calibration");
        check(GoalCameraPreview.evaluate(pitched, 34, targets).valid,
                "generic preview still exposes unfiltered diagnostic poses");
    }

    private static void rowAxisPreservesTagOrderAndAppliesCameraRotation() {
        List<GoalCameraPreview.Target> targets = Arrays.asList(rowTarget(37, Double.NaN),
                rowTarget(36, Double.NaN), rowTarget(34, Double.NaN));
        GoalCameraPreview.Result reference = GoalCameraPreview.evaluate(simpleMount(), 34, targets);
        close(-90, reference.rowAxisDeg, "increasing tag IDs point right, even with reversed detection order");
        GoalCameraPreview.Result yawed = GoalCameraPreview.evaluate(
                mount(90, 3, 4, 123, -456, 0, 10), 34, targets);
        close(0, yawed.rowAxisDeg, "camera yaw rotates the axis without changing it for mounting offsets");

        List<GoalCameraPreview.Target> rolledTargets = new ArrayList<>();
        double roll = Math.PI / 6;
        for (int index : new int[]{0, 2, 3}) {
            double offsetIn = TAG_X[index];
            rolledTargets.add(new GoalCameraPreview.Target(34 + index,
                    (10 + offsetIn * Math.cos(roll)) * INCH, -offsetIn * Math.sin(roll) * INCH,
                    40 * INCH, 0, 0, Double.NaN));
        }
        GoalCameraCalibration.Mount rolledMount = new GoalCameraCalibration.Mount(
                true, 30, 3, 4, 123, -456, 45, 30, 10);
        GoalCameraPreview.Result rolled = GoalCameraPreview.evaluate(rolledMount, 34, rolledTargets);
        check(rolled.rowReferenceValid && !rolled.valid, "signed axis can survive unusable opening Euler angles");
        close(-60, rolled.rowAxisDeg, "roll correction restores horizontal row before pitch and yaw");
    }

    private static void tiltedRowCanRetainItsCenterWithoutAnAxis() {
        List<GoalCameraPreview.Target> targets = new ArrayList<>();
        for (int index : new int[]{0, 2, 3}) {
            targets.add(new GoalCameraPreview.Target(34 + index, (10 + 0.8 * TAG_X[index]) * INCH,
                    0.6 * TAG_X[index] * INCH, 40 * INCH, 0, 0, Double.NaN));
        }
        GoalCameraPreview.Result result = GoalCameraPreview.evaluate(simpleMount(), 34, targets);
        check(result.rowReferenceValid, "axis horizontal test does not invalidate existing row center");
        close(Math.toDegrees(Math.atan2(-10, 40)), result.rowBearingDeg, "vertical slope does not alter row center");
        check(Double.isNaN(result.rowAxisDeg), "nonhorizontal row cannot provide an axis");
    }

    private static void check(boolean condition, String description) {
        if (!condition) throw new AssertionError(description);
    }

    private static void close(double expected, double actual, String description) {
        if (!Double.isFinite(actual) || Math.abs(expected - actual) > 1e-7) {
            throw new AssertionError(description + ": expected " + expected + ", got " + actual);
        }
    }
}
