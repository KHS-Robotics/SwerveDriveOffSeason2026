package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;

import java.util.jar.Attributes.Name;

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.ClosedLoopSlot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.SwerveDriveConstants;

import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.ResetMode;

public class SwerveModule extends SubsystemBase {
    private SparkMax pivotMotor;
    private SparkMax driveMotor;
    private CANcoder pivotEncoder;
    private double offsetAngle;
    private final PIDController pivotPID;
    private String name;

    private SparkClosedLoopController drivePID;
    private final SimpleMotorFeedforward driveFeedForward;

    public SwerveModule(String name, int pivotId, int driveId, int pivotEncoderId, double offsetAngle) {
        pivotMotor = new SparkMax(pivotId, MotorType.kBrushless);
        pivotEncoder = new CANcoder(pivotEncoderId);
        this.offsetAngle = offsetAngle;
        this.name = name;

        var driveEncoderConfig = new EncoderConfig()
        .positionConversionFactor(Constants.SwerveDriveConstants.kDriveEncoderPositionConversionFactor)
        .velocityConversionFactor(Constants.SwerveDriveConstants.kDriveEncoderVelocityConversionFactor);
    var driveClosedLoopConfig = new ClosedLoopConfig()
        .pid(Constants.SwerveDriveConstants.DRIVE_MODULE_P, Constants.SwerveDriveConstants.DRIVE_MODULE_I, Constants.SwerveDriveConstants.DRIVE_MODULE_D, ClosedLoopSlot.kSlot0);
    var driveMotorConfig = new SparkMaxConfig()
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(40)
        .inverted(false)
        // .apply(driveEncoderConfig)
        .apply(driveClosedLoopConfig);
    driveMotor = new SparkMax(driveId, MotorType.kBrushless);
    driveMotor.configure(driveMotorConfig, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);


        drivePID = driveMotor.getClosedLoopController();
        driveFeedForward = new SimpleMotorFeedforward(SwerveDriveConstants.DRIVE_MODULE_KS,
                SwerveDriveConstants.DRIVE_MODULE_KV, SwerveDriveConstants.DRIVE_MODULE_KA);

        pivotPID = new PIDController(SwerveDriveConstants.DRIVE_MODULE_PIVOT_P,
                SwerveDriveConstants.DRIVE_MODULE_PIVOT_I, SwerveDriveConstants.DRIVE_MODULE_PIVOT_D);
        pivotPID.enableContinuousInput(-180, 180);
        pivotPID.setTolerance(1);

    }

    @Override
    public void initSendable(SendableBuilder builder) {
        super.initSendable(builder);
        builder.addDoubleProperty(name + "-angle", () -> getAngle(), null);
    }

    @Override
    public void periodic() {
    }

    public void stop() {
        pivotMotor.stopMotor();
        driveMotor.stopMotor();
    }

    /**
     * Tells the module to go in a certain speed or direction
     * 
     * @param speed     how fast the module moves speed meters per second
     * @param direction the angle of the module in degrees
     */
    public void setModuleVelocity(double speed, double direction) {
        // TODO: Implement how fast the moudle will go and where
        // pivot
        var currentPivotAngle = getAngle();
        var targetPivotAngle = direction;
        var pivotOutput = MathUtil.clamp(pivotPID.calculate(currentPivotAngle, targetPivotAngle), -1, 1);
        pivotMotor.set(pivotOutput);

        // drive
        var driveOutput = speed;
        drivePID.setSetpoint(driveOutput, SparkMax.ControlType.kVoltage, ClosedLoopSlot.kSlot0,
                driveFeedForward.calculate(driveOutput));

    }

    public void setModuleState(SwerveModuleState state) {
        setModuleVelocity(state.speedMetersPerSecond, state.angle.getDegrees());
    }

    public double getAngle() {
        double voltage = pivotEncoder.getAbsolutePosition().getValueAsDouble();
        double angle = voltage * 360 + offsetAngle;

        if (angle > 0) {
            angle %= 360;
            if (angle > 180) {
                angle -= 360;
            }
        } else if (angle < 0) {
            angle %= -360;
            if (angle < -180) {
                angle += 360;
            }
        }

        return angle;
    }

}
