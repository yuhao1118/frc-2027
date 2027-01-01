package com.pathplanner.lib.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.Measure;
import org.wpilib.units.measure.Force;

/** Utility class for flipping positions/rotations to the other side of the field */
public class FlippingUtil {

  /** The type of symmetry for the current field */
  public static FieldSymmetry symmetryType = FieldSymmetry.kRotational;

  /** Enum representing the different types of field symmetry */
  public enum FieldSymmetry {

    /**
     * Field is rotationally symmetric. i.e. the red alliance side is the blue alliance side rotated
     * by 180 degrees
     */
    kRotational,
    /** Field is mirrored vertically over the center of the field */
    kMirrored
  }

  /**
   * Flip a field position to the other side of the field, around the field center
   *
   * @param pos The position to flip
   * @return The flipped position
   */
  public static Translation2d flipFieldPosition(Translation2d pos) {
    return switch (symmetryType) {
      case kMirrored -> new Translation2d(-pos.getX(), pos.getY());
      case kRotational -> new Translation2d(-pos.getX(), -pos.getY());
    };
  }

  /**
   * Flip a field rotation to the other side of the field, around the field center
   *
   * @param rotation The rotation to flip
   * @return The flipped rotation
   */
  public static Rotation2d flipFieldRotation(Rotation2d rotation) {
    return switch (symmetryType) {
      case kMirrored -> Rotation2d.PI.minus(rotation);
      case kRotational -> rotation.minus(Rotation2d.PI);
    };
  }

  /**
   * Flip a field pose to the other side of the field, around the field center
   *
   * @param pose The pose to flip
   * @return The flipped pose
   */
  public static Pose2d flipFieldPose(Pose2d pose) {
    return new Pose2d(
        flipFieldPosition(pose.getTranslation()), flipFieldRotation(pose.getRotation()));
  }

  /**
   * Flip field relative chassis speeds for the other side of the field, maintaining a blue alliance
   * origin
   *
   * @param fieldSpeeds Field relative chassis speeds
   * @return Flipped speeds
   */
  public static ChassisVelocities flipFieldSpeeds(ChassisVelocities fieldSpeeds) {
    return switch (symmetryType) {
      case kMirrored -> new ChassisVelocities(-fieldSpeeds.vx, fieldSpeeds.vy, -fieldSpeeds.omega);
      case kRotational ->
          new ChassisVelocities(-fieldSpeeds.vx, -fieldSpeeds.vy, fieldSpeeds.omega);
    };
  }

  /**
   * Flip an array of drive feedforwards for the other side of the field. Only does anything if
   * mirrored symmetry is used
   *
   * @param feedforwards Array of drive feedforwards
   * @return The flipped feedforwards
   */
  public static double[] flipFeedforwards(double[] feedforwards) {
    return switch (symmetryType) {
      case kMirrored -> {
        if (feedforwards.length == 4) {
          yield new double[] {feedforwards[1], feedforwards[0], feedforwards[3], feedforwards[2]};
        }
        yield feedforwards;
      }
      case kRotational -> feedforwards;
    };
  }

  /** Swaps the left and right module feedforwards for mirrored fields, preserving their units. */
  public static <T extends Measure<?>> T[] flipFeedforwards(T[] feedforwards) {
    if (symmetryType == FieldSymmetry.kRotational) return feedforwards;
    var flipped = feedforwards.clone();
    if (flipped.length == 4) {
      flipped[0] = feedforwards[1];
      flipped[1] = feedforwards[0];
      flipped[2] = feedforwards[3];
      flipped[3] = feedforwards[2];
    }
    return flipped;
  }

  /**
   * Flip an array of drive feedforward X components for the other side of the field. Only does
   * anything if mirrored symmetry is used
   *
   * @param feedforwardXs Array of drive feedforward X components
   * @return The flipped feedforward X components
   */
  public static double[] flipFeedforwardXs(double[] feedforwardXs) {
    return flipFeedforwards(feedforwardXs);
  }

  /** Flips the robot-relative X force components for each module. */
  public static Force[] flipFeedforwardXs(Force[] feedforwardXs) {
    return flipFeedforwards(feedforwardXs);
  }

  /**
   * Flip an array of drive feedforward Y components for the other side of the field. Only does
   * anything if mirrored symmetry is used
   *
   * @param feedforwardYs Array of drive feedforward Y components
   * @return The flipped feedforward Y components
   */
  public static double[] flipFeedforwardYs(double[] feedforwardYs) {
    var flippedFeedforwardYs = flipFeedforwards(feedforwardYs);
    return switch (symmetryType) {
      case kMirrored -> {
        // Y directions also need to be inverted
        for (int i = 0; i < flippedFeedforwardYs.length; ++i) {
          flippedFeedforwardYs[i] *= -1;
        }
        yield flippedFeedforwardYs;
      }
      case kRotational -> flippedFeedforwardYs;
    };
  }

  /** Flips the robot-relative Y force components, reversing their sign on mirrored fields. */
  public static Force[] flipFeedforwardYs(Force[] feedforwardYs) {
    var flipped = flipFeedforwards(feedforwardYs);
    if (symmetryType == FieldSymmetry.kMirrored) {
      for (int i = 0; i < flipped.length; i++) {
        flipped[i] = flipped[i].unaryMinus();
      }
    }
    return flipped;
  }
}
