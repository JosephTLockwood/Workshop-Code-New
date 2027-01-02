// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import com.limelightvision.FiducialTarget;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateConfig;
import com.limelightvision.PoseEstimateType;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.command3.Scheduler;
import org.wpilib.telemetry.Telemetry;

/**
 * Sends AprilTag pose estimates from every Limelight on the robot to the drivetrain's pose
 * estimator, so the camera pulls odometry back toward the truth. LimelightLib checks each estimate
 * against the rules set here and scores how much to trust it.
 *
 * <p>A camera does not drive anything, so this is not a {@code Mechanism}. It runs from the
 * scheduler's periodic list instead, every loop and in every mode.
 */
public class Vision {
  private final CommandSwerveDrivetrain drivetrain;
  private final List<Limelight> cameras = new ArrayList<>();

  /**
   * @param drivetrain the drivetrain whose pose estimate the cameras correct
   * @param cameraNames each camera's NetworkTables name, exactly as set in its web interface
   */
  public Vision(CommandSwerveDrivetrain drivetrain, String... cameraNames) {
    this.drivetrain = drivetrain;
    // MegaTag1, for two or more tags. Its heading is a real measurement, so it can fix ours.
    PoseEstimateConfig megaTag1 =
        PoseEstimateConfig.defaultMT1()
            .withMinTagCount(2)
            // Past 4 meters a tag is too small in the picture to trust.
            .withMaxAvgTagDistance(4.0)
            // Standard deviations for one tag 1 meter away: meters, then radians.
            .withStdDevXY(0.02)
            .withStdDevTheta(0.06)
            // Scale by distance squared, divided by the tag count.
            .withStdDevDistanceScaling(2.0)
            .withStdDevTagCountDivision(1.0);
    // MegaTag2, for one tag. Its position is steadier, so it starts at half. It uses our heading,
    // so the default leaves its heading untrusted.
    PoseEstimateConfig megaTag2 =
        PoseEstimateConfig.defaultMT2()
            .withMaxAvgTagDistance(4.0)
            .withStdDevXY(0.01)
            .withStdDevDistanceScaling(2.0)
            .withStdDevTagCountDivision(1.0);
    for (String name : cameraNames) {
      Limelight camera =
          new Limelight(name)
              .withPoseEstimateConfig_MT1(megaTag1)
              .withPoseEstimateConfig_MT2(megaTag2);
      cameras.add(camera);
    }
    Scheduler.getDefault().addPeriodic(() -> update());
  }

  private void update() {
    // Tell every camera which way the robot faces, for MegaTag2.
    Limelight.setSharedRobotOrientation(drivetrain.getPose().getRotation().getDegrees());

    for (Limelight camera : cameras) {
      // Every picture since the last loop, oldest first, so none is skipped or used twice.
      for (LimelightResults frame : camera.readResultsQueue()) {
        // Where each tag on its own says the robot is, for recording spots on calibration day.
        for (FiducialTarget tag : frame.fiducialTargets) {
          if (tag.fielded && tag.ambiguity < 0.7) { // the same check as TagPose
            String name = "Vision/" + camera.getName() + "/PoseFromTag" + tag.fiducialId;
            Telemetry.log(name, tag.getRobotPose_FieldSpace().toPose2d());
          }
        }

        // Two or more tags: MegaTag1, which can fix our heading too.
        PoseEstimate estimate = camera.getPoseEstimate(frame, PoseEstimateType.MT1_WPIBLUE);
        if (estimate.fieldedTagCount < 2) {
          // One tag: MegaTag2, which borrows our heading and finds only position.
          estimate = camera.getPoseEstimate(frame, PoseEstimateType.MT2_WPIBLUE);
        }
        // False when the picture broke one of the rules.
        if (estimate.isValid()) {
          drivetrain.addVisionMeasurement(
              estimate.pose, estimate.timestampSeconds, estimate.stdDevs);
        }
      }
    }
  }
}
