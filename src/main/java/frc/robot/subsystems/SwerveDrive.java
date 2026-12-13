package frc.robot.subsystems;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotMap;
import frc.robot.Constants.SwerveDriveConstants;

public class SwerveDrive extends SubsystemBase {
    private SwerveModule frontLeft;
    private SwerveModule frontRight;
    private SwerveModule backLeft;
    private SwerveModule backRight;

    private AHRS navx;

    // Locations for the swerve drive modules relative to the robot center.
    private Translation2d m_frontLeftLocation = new Translation2d(SwerveDriveConstants.kTranslationXOffset,
            SwerveDriveConstants.kTranslationYOffset);
    private Translation2d m_frontRightLocation = new Translation2d(SwerveDriveConstants.kTranslationXOffset,
            -SwerveDriveConstants.kTranslationYOffset);
    private Translation2d m_backLeftLocation = new Translation2d(-SwerveDriveConstants.kTranslationXOffset,
            SwerveDriveConstants.kTranslationYOffset);
    private Translation2d m_backRightLocation = new Translation2d(-SwerveDriveConstants.kTranslationXOffset,
            -SwerveDriveConstants.kTranslationYOffset);

    // Creating my kinematics object using the module locations
    private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
            m_frontLeftLocation, m_frontRightLocation, m_backLeftLocation, m_backRightLocation);

    public SwerveDrive() {
        frontLeft = new SwerveModule("FL" , RobotMap.kFrontLeftPivotMotorId, RobotMap.kFrontLeftDriveMotorId,
                RobotMap.kFrontLeftPivotEncoderId, SwerveDriveConstants.kFrontLeftOffset);
        frontRight = new SwerveModule("FR", RobotMap.kFrontRightPivotMotorId, RobotMap.kFrontRightDriveMotorId,
                RobotMap.kFrontRightPivotEncoderId, SwerveDriveConstants.kFrontRightOffset);
        backLeft = new SwerveModule("BL", RobotMap.kBackLeftPivotMotorId, RobotMap.kBackLeftDriveMotorId,
                RobotMap.kBackLeftPivotEncoderId, SwerveDriveConstants.kBackLeftOffsetDegrees);
        backRight = new SwerveModule("BR", RobotMap.kBackRightPivotMotorId, RobotMap.kBackRightDriveMotorId,
                RobotMap.kBackRightPivotEncoderId, SwerveDriveConstants.kBackRightOffsetDegrees);
        navx = new AHRS(NavXComType.kUSB1);

        SmartDashboard.putData("FL", frontLeft);
        SmartDashboard.putData("FR", frontRight);
        SmartDashboard.putData("BL", backLeft);
        SmartDashboard.putData("BR", backRight);
    }

    public Rotation2d getRotation() {
        return navx.getRotation2d();
    }

    public double getAngleDegrees() {
        return getRotation().getDegrees();
    }

    public void stop() {
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }

    /**
     * This moves the swervedrive
     * 
     * @param vx                 speed in x direction in meters per second
     * @param vy                 speed in y direction in meters per second
     * @param omega              rotation in radians
     * @param fieldOrientedDrive False for robot oriented, true for field oriented
     */
    public void set(double vx, double vy, double omega, boolean fieldOrientedDrive) {
        SwerveModuleState[] moduleStates = new SwerveModuleState[4];
        if (fieldOrientedDrive) {
            ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                    vx, vy, omega, getRotation());
            // Now use this in our kinematics
            moduleStates = kinematics.toSwerveModuleStates(speeds);
        } else {
            ChassisSpeeds speeds = new ChassisSpeeds(vx, vy, omega);
            // Convert to module states
            moduleStates = kinematics.toSwerveModuleStates(speeds);
        }
        // Front left module state
        SwerveModuleState frontLeftState = moduleStates[0];
        // Front right module state
        SwerveModuleState frontRightState = moduleStates[1];
        // Back left module state
        SwerveModuleState backLeftState = moduleStates[2];
        // Back right module state
        SwerveModuleState backRightState = moduleStates[3];

        // set the states
        //frontLeft.setModuleState(frontLeftState);
        //frontRight.setModuleState(frontRightState);
       // backLeft.setModuleState(backLeftState);
        //Needs further testing
        backRight.setModuleState(backRightState); 
        
    }
}
