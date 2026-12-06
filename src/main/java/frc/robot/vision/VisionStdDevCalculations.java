package frc.robot.vision;

import frc.utils.math.StandardDeviations2D;

public class VisionStdDevCalculations {

    public static final StandardDeviations2D DEFAULT_STD_DEVS =
            new StandardDeviations2D(0.0003, 0.0003, 0.003);

    private VisionStdDevCalculations() {
    }

    public static StandardDeviations2D byTagDistanceSquared(
            double tagDistanceFromCamera,
            StandardDeviations2D minStdDevs,
            StandardDeviations2D stdDevFactors
    ) {
        double tagDistanceSquared = Math.pow(tagDistanceFromCamera, 2);

        return new StandardDeviations2D(
                Math.max(minStdDevs.xStandardDeviations(), stdDevFactors.xStandardDeviations() * tagDistanceSquared),
                Math.max(minStdDevs.yStandardDeviations(), stdDevFactors.yStandardDeviations() * tagDistanceSquared),
                Math.max(minStdDevs.angleStandardDeviations(), stdDevFactors.angleStandardDeviations() * tagDistanceSquared)
        );
    }

    public static StandardDeviations2D byExponentialTagDistanceDividedByPoweredVisibleTags(
            double numberOfVisibleTags,
            double tagDistanceFromCamera,
            StandardDeviations2D tagDistanceFactors,
            StandardDeviations2D stdDevFactors,
            StandardDeviations2D visibleTagsExponents,
            StandardDeviations2D stdDevAdditions
    ) {
        return new StandardDeviations2D(
                Math.exp(tagDistanceFactors.xStandardDeviations() * tagDistanceFromCamera)
                        * stdDevFactors.xStandardDeviations()
                        / Math.pow(numberOfVisibleTags, visibleTagsExponents.xStandardDeviations())
                        + stdDevAdditions.xStandardDeviations(),
                Math.exp(tagDistanceFactors.yStandardDeviations() * tagDistanceFromCamera)
                        * stdDevFactors.yStandardDeviations()
                        / Math.pow(numberOfVisibleTags, visibleTagsExponents.yStandardDeviations())
                        + stdDevAdditions.yStandardDeviations(),
                Math.exp(tagDistanceFactors.angleStandardDeviations() * tagDistanceFromCamera)
                        * stdDevFactors.angleStandardDeviations()
                        / Math.pow(numberOfVisibleTags, visibleTagsExponents.angleStandardDeviations())
                        + stdDevAdditions.angleStandardDeviations()
        );
    }

}