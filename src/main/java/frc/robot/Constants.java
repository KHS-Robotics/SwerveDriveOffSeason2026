// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class SwerveDriveConstants {
    public final static double kTranslationXOffset = Units.inchesToMeters(8.25);
    public final static double kTranslationYOffset = Units.inchesToMeters(8.25);

    public static final double DRIVE_MODULE_PIVOT_P = 0.007;
    public static final double DRIVE_MODULE_PIVOT_I = 0.0;
    public static final double DRIVE_MODULE_PIVOT_D = 0.0001;

    public static final double DRIVE_MODULE_KS = 0.11408;
    public static final double DRIVE_MODULE_KV = 3.2717;
    public static final double DRIVE_MODULE_KA = 0.17904;

    public static final double DRIVE_MODULE_P = 0.01;
    public static final double DRIVE_MODULE_I = 0;
    public static final double DRIVE_MODULE_D = 0;

    public static final double kFrontLeftOffset = 225;
    public static final double kFrontRightOffset = 135;
    public static final double kBackLeftOffsetDegrees = 315;
    public static final double kBackRightOffsetDegrees = 45;

    public static final double SDS_L2_DRIVE_GEARING = 6.75;
    public static final double kDriveWheelRadiusMeters = Units.inchesToMeters(2);
    public static final double kDriveEncoderPositionConversionFactor = (2 * Math.PI * kDriveWheelRadiusMeters)
      / SDS_L2_DRIVE_GEARING;
    public static final double kDriveEncoderVelocityConversionFactor = kDriveEncoderPositionConversionFactor / 60.0;
  }
}
