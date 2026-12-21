// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimateType;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.FlippingUtil;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.simulation.OnboardIMUSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.smartdashboard.FieldObject2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.command2.Command;
import org.wpilib.command2.Command.InterruptionBehavior;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.utils.Constants.VisionConstants;
import frc.robot.utils.Constants.SwerveConstants;
import frc.robot.utils.Configs.SwerveConfigs;
import frc.robot.utils.Configs.VisionConfigs;

//#region
/// NOTES:
/// - Works by adjusting the state of each swerve module individually. The states are calculated through inverse kinematics
/// - Desaturating wheel speeds makes sure they are below the max attainable speed 
/// - This class is a singleton because it makes sense - I mean, there's only one drivebase per robot anyway
/// - getRawGyroHeading() = pose estimation input, getFieldHeading() = pose, auto-alignment, Limelight yaw, pathplanner pose, getDriverHeading() = real driver input
///   * getDriverHeading() over getRawGyroHeading() for drive() because it is odometry based and always is relative to field
/// - Nested classes are used to organize source code of drivebase
//#endregion
public class SwerveDrivebase extends SubsystemBase {

  private final SwerveModule m_frontLeft; 
  private final SwerveModule m_frontRight;
  private final SwerveModule m_backLeft;
  private final SwerveModule m_backRight;
  private final SwerveDriveKinematics m_kinematics;
  private final OnboardIMU m_gyro = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);
  private ChassisVelocities m_lastRobotRelativeSpeeds = new ChassisVelocities();

  public final SwerveSimulation simulation;
  public final SwerveOdometry odometry;
  public final SwerveAutoAlignment autoAlignment;
  public final SwerveAutonomous autonomous;
  public final SwerveDynamicTuning dynamicTuning;
  public final Vision vision;

  private static class SwerveSingleton {
    private static final SwerveDrivebase instance = new SwerveDrivebase();
  }

  /** Creates the swerve drivebase and initializes its modules, kinematics, and etc */
  private SwerveDrivebase() {
    m_gyro.resetYaw();

    m_frontLeft = new SwerveModule(
      SwerveConstants.kFrontLeftDriveID,
      SwerveConstants.kFrontLeftTurnID,
      SwerveConstants.kFrontLeftCANCoderID,
      SwerveConstants.kFrontLeftCANCoderMagnetOffset
    );

    m_frontRight = new SwerveModule(
      SwerveConstants.kFrontRightDriveID,
      SwerveConstants.kFrontRightTurnID,
      SwerveConstants.kFrontRightCANCoderID,
      SwerveConstants.kFrontRightCANCoderMagnetOffset
    );

    m_backLeft = new SwerveModule(
      SwerveConstants.kBackLeftDriveID,
      SwerveConstants.kBackLeftTurnID,
      SwerveConstants.kBackLeftCANCoderID,
      SwerveConstants.kBackLeftCANCoderMagnetOffset
    );

    m_backRight = new SwerveModule(
      SwerveConstants.kBackRightDriveID,
      SwerveConstants.kBackRightTurnID,
      SwerveConstants.kBackRightCANCoderID,
      SwerveConstants.kBackRightCANCoderMagnetOffset
    );

    m_kinematics = new SwerveDriveKinematics(
      new Translation2d(SwerveConstants.kWheelBase / 2, SwerveConstants.kTrackWidth / 2),
      new Translation2d(SwerveConstants.kWheelBase / 2, -SwerveConstants.kTrackWidth / 2),
      new Translation2d(-SwerveConstants.kWheelBase / 2, SwerveConstants.kTrackWidth / 2),
      new Translation2d(-SwerveConstants.kWheelBase / 2, -SwerveConstants.kTrackWidth / 2)
    );

    simulation = new SwerveSimulation(); // swerve subclasses should be declared here after kinematics and modules are set up
    odometry = new SwerveOdometry(simulation); 
    autoAlignment = new SwerveAutoAlignment(odometry);
    autonomous = new SwerveAutonomous(odometry);
    dynamicTuning = new SwerveDynamicTuning(autoAlignment);
    vision = new Vision( 
      new Limelight(
        VisionConstants.kFrontLimelightName,
        VisionConstants.kFrontLimelightPose
      )
    );
  }

  /** Returns the instance of the SwerveDrivebase singleton */
  public static SwerveDrivebase getInstance() {
    return SwerveSingleton.instance;
  }

  /** Drives the robot with the given chassis speeds, optionally relative to the field. */
  public void drive(double vx, double vy, double omega, boolean fieldRelative) { 
    SwerveModuleVelocity[] m_swerveModuleStates;

    if(fieldRelative) {
      m_swerveModuleStates = m_kinematics.toSwerveModuleVelocities(
        //ChassisVelocities.fromFieldRelativeSpeeds(vx, vy, omega, getDriverHeading())
        new ChassisVelocities(vx, vy, omega).toRobotRelative(odometry.getDriverHeading())
      );
    } else {
      m_swerveModuleStates = m_kinematics.toSwerveModuleVelocities(new ChassisVelocities(vx, vy, omega));
    }

    m_swerveModuleStates = SwerveDriveKinematics.desaturateWheelVelocities(
      m_swerveModuleStates, SwerveConstants.kMaxMetersPerSecond
    );

    m_frontLeft.setDesiredState(m_swerveModuleStates[0]);
    m_frontRight.setDesiredState(m_swerveModuleStates[1]);
    m_backLeft.setDesiredState(m_swerveModuleStates[2]);
    m_backRight.setDesiredState(m_swerveModuleStates[3]);

    m_lastRobotRelativeSpeeds = m_kinematics.toChassisVelocities(m_swerveModuleStates);
  }

  /** Returns the current robot heading based on the raw gyro value. */
  public Rotation2d getRawGyroHeading() { 
    return Rotation2d.fromRadians(m_gyro.getYawRadians());
  }

  /** Updates PID constants, logs some data, and updates the dashboard field display each scheduler loop. */
  @Override
  public void periodic() { 
    dynamicTuning.tunePIDControllers();
    simulation.updateField(odometry.getPose());
    logData();

  }

  /** Advances the simulated heading and module positions each simulation loop. */
  @Override
  public void simulationPeriodic() {
    simulation.update();
  }

  /** Logs gyro and module telemetry to SmartDashboard. */
  public void logData() {
    Telemetry.log("Swerve/gyro", getRawGyroHeading().getDegrees());
    Telemetry.log("Swerve/Module States", new SwerveModuleVelocity[]{
      m_frontLeft.odometry.getState(),
      m_frontRight.odometry.getState(),
      m_backLeft.odometry.getState(),
      m_backRight.odometry.getState()
    });
    // m_frontLeft.logData("Front Left"); // spouts a lot of data so commented out for now
    // m_frontRight.logData("Front Right");
    // m_backLeft.logData("Back Left");
    // m_backRight.logData("Back Right");
  }

  /** Puts the drivebase in a defensive position where the wheels point towards the center & make the robot harder to shove. Best for scoring */
  public Command applyXLock() {
    return Commands.run(() -> {
      SwerveModuleVelocity[] m_swerveModuleStates = new SwerveModuleVelocity[]{
        new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(45)),
        new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(-45)),
        new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(-45)),
        new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(45))
      };

      m_frontLeft.setDesiredState(m_swerveModuleStates[0]);
      m_frontRight.setDesiredState(m_swerveModuleStates[1]);
      m_backLeft.setDesiredState(m_swerveModuleStates[2]);
      m_backRight.setDesiredState(m_swerveModuleStates[3]);

      m_lastRobotRelativeSpeeds = m_kinematics.toChassisVelocities(m_swerveModuleStates); 
    }, this);
  }





  //#region
  /// NOTES:
  /// - Calculates an estimated position of the robot on the field given field data from encoders, the gyro, and Limelight/vision
  /// - The readings are given/updated through periodic()
  /// - Standard deviation is used to tell the pose estimator/odometry how much to trust a sensor. 
  /// - The trust on vision is dynamic through # of tags, distance, etc.
  /// - Pathplanner is very important for odometry as it returns the field data for auto after it's done + acts as starting poses
  /// - StatusSignal<T>s are used to return module data over the motors returning them directly for tracking the timestamp between updates
  ///    * They cache their data as well for less memory usage (I think) instead of repeatedly getting data from the motors
  //#endregion
  public class SwerveOdometry {

    //#region fields

    private SwerveSimulation m_simulation;

    private final SwerveDrivePoseEstimator m_poseEstimator; // odometry

    private BaseStatusSignal[] m_odometrySignals = {
      m_frontLeft.odometry.m_drivePositionSignal,
      m_frontLeft.odometry.m_driveVelocitySignal,
      m_frontLeft.odometry.m_turnPositionSignal,

      m_frontRight.odometry.m_drivePositionSignal,
      m_frontRight.odometry.m_driveVelocitySignal,
      m_frontRight.odometry.m_turnPositionSignal,

      m_backLeft.odometry.m_drivePositionSignal,
      m_backLeft.odometry.m_driveVelocitySignal,
      m_backLeft.odometry.m_turnPositionSignal,
      
      m_backRight.odometry.m_drivePositionSignal,
      m_backRight.odometry.m_driveVelocitySignal,
      m_backRight.odometry.m_turnPositionSignal,
    };

    private TunableBoolean m_limelightToggleTunable = Tunables.addBoolean("Swerve/Odometry/Use Limelight pose", true);

    //#endregion

    /** Should be called in Drivebase constructor */
    public SwerveOdometry(SwerveSimulation m_simulation) {
      this.m_simulation = m_simulation;

      m_poseEstimator = new SwerveDrivePoseEstimator(
        m_kinematics, 
        getRawGyroHeading(), 
        getModulePositions(), 
        new Pose2d()
      );

    }

    /** Updates odometry from modules, gyro, & vision. Ideal to be called in addPerioidc() for quicker sampling (ex. 5 ms loop time + 1 ms offset) */
    public void periodic() {
      BaseStatusSignal.refreshAll(m_odometrySignals); // refresh all status signals b4 updating odometry
      
      m_poseEstimator.updateWithTime(
        getTimestampAvgSeconds(),
        getRawGyroHeading(),
        getModulePositions()
      );

      boolean useVisionPoseToggle = m_limelightToggleTunable.get(); 
      boolean isValidYawRate = vision.isYawRateValid(m_gyro.getGyroRateZ());

      if (useVisionPoseToggle && RobotBase.isReal() && isValidYawRate) 
        vision.updatePoseWithVision(m_poseEstimator, getFieldHeading().getDegrees());

    }

    /** Returns all module positions in the order expected by the swerve kinematics. */
    private SwerveModulePosition[] getModulePositions() {
      return new SwerveModulePosition[] {
        m_frontLeft.odometry.getPosition(),
        m_frontRight.odometry.getPosition(),
        m_backLeft.odometry.getPosition(),
        m_backRight.odometry.getPosition()
      };
    }

    /** Returns the current estimated robot pose. (Also relied on for auto-align) */
    public Pose2d getPose() {
      return m_poseEstimator.getEstimatedPosition();
    }

    /** Returns the current robot heading based on the field and odometry. */
    public Rotation2d getFieldHeading() {
      // does not need the simulation conditional because it will not be used in simulation, but its counterpart above will
      return getPose().getRotation();
    }

    /** Returns the current robot heading based on odometry and the current aliance. */
    public Rotation2d getDriverHeading() {
      Rotation2d heading = getFieldHeading();

      if (shouldFlipPathForAlliance()) return heading.plus(Rotation2d.fromDegrees(180));
      return heading;
    }

    /** Returns a supplier that supplies the pose of the robot */
    public Supplier<Pose2d> getPoseSupplier() {
      return () -> {
        return getPose();
      };
    }

    /** Resets drive encoder distance and starts odometry from the given pose. */
    public void reset(Pose2d pose) {
      m_poseEstimator.resetPosition(getRawGyroHeading(), getModulePositions(), pose);
    }

    /** Lets me flip the alliance the autos are based on dynamically in simulation and still works for real use */
    public boolean shouldFlipPathForAlliance() {
      if (RobotBase.isSimulation()) 
        return !m_simulation.m_simToggleTunable.get(); 
      return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }

    /** Calculates the average timestamp between updates from all modules */
    private double getTimestampAvgSeconds() {
      return (
        m_frontLeft.odometry.getTimestampSeconds()
        + m_frontRight.odometry.getTimestampSeconds()
        + m_backLeft.odometry.getTimestampSeconds()
        + m_backRight.odometry.getTimestampSeconds()
      ) / 4.0;
    }

  }

  //#region
  /// NOTES:
  /// - Each module holds "fake" values of data - turn position, distance, and velocity
  /// - The false data of the gyroscope is the simulation heading
  /// - The Field2d is used for both the actual robot movement out of simulation and the simulated movement during simulation
  /// - The best way to think of simulation is the ideal movement of the robot from input
  /// - Helped me to fix a lot of bugs lol
  //#endregion
  public class SwerveSimulation {

    //#region fields

    private final Field2d m_field; 
    private final FieldObject2d m_frontLeftObject2d;
    private final FieldObject2d m_frontRighObject2d;
    private final FieldObject2d m_backLeftObject2d;
    private final FieldObject2d m_backRightObject2d;
    private Rotation2d m_simHeading = new Rotation2d(); 
    private TunableBoolean m_simToggleTunable = Tunables.addBoolean("Swerve/Simulation/(Simulation Only) Blue Alliance", true);
    
    //#endregion

    /** Should be called in Drivebase constructor */
    public SwerveSimulation() {
      m_field = new Field2d();
      m_frontLeftObject2d = m_field.getObject("Front Left Module");
      m_frontRighObject2d = m_field.getObject("Front Right Module");
      m_backLeftObject2d = m_field.getObject("Back Left Module");
      m_backRightObject2d = m_field.getObject("Back Right Module");
    }

    /** Advances the simulated heading and module positions each simulation loop. */
    public void update() {
      double delay = 0.02;
    
      m_simHeading = m_simHeading.plus(Rotation2d.fromRadians(m_lastRobotRelativeSpeeds.omega * delay));
      OnboardIMUSim.setYaw(m_simHeading.getRadians());

      m_frontLeft.simulation.update(delay);
      m_frontRight.simulation.update(delay);
      m_backLeft.simulation.update(delay);
      m_backRight.simulation.update(delay);
    }

    /** Updates the simulation field (should be called after pose estimation is updated) */
    public void updateField(Pose2d pose) {

      m_field.setRobotPose(pose);

      m_frontLeftObject2d.setPose(pose.transformBy(
        new Transform2d(
          new Translation2d(SwerveConstants.kWheelBase / 2,  SwerveConstants.kTrackWidth / 2), 
          m_frontLeft.odometry.getState().angle
        )
      ));
      m_frontRighObject2d.setPose(pose.transformBy(
        new Transform2d(
          new Translation2d(SwerveConstants.kWheelBase / 2,  -SwerveConstants.kTrackWidth / 2), 
          m_frontRight.odometry.getState().angle
        )
      ));
      m_backLeftObject2d.setPose(pose.transformBy(
        new Transform2d(
          new Translation2d(-SwerveConstants.kWheelBase / 2,  SwerveConstants.kTrackWidth / 2), 
          m_backLeft.odometry.getState().angle
        )
      ));
      m_backRightObject2d.setPose(pose.transformBy(
        new Transform2d(
          new Translation2d(-SwerveConstants.kWheelBase / 2,  -SwerveConstants.kTrackWidth / 2), 
          m_backRight.odometry.getState().angle
        )
      ));

      Telemetry.log("Swerve/Simulation/Field", m_field);
    }

  }

  //#region
  /// NOTES:
  /// - Reducing the load on the drivers is very important during the game!!!! a.k.a assisting movement through code
  /// - Auto-alignment makes it easier for a driver to move to a certain destination
  /// - Auto-alignment can be based on odometry and/or Limelight vision
  /// - Using a profiled PID is better than a PID, because of the relationship between error and distance; farther = more aggresive on the motors = bad
  //#endregion
  public class SwerveAutoAlignment {

    //#region fields

    private SwerveOdometry m_odometry;

    private ProfiledPIDController m_autoAlignPID; 
    private ProfiledPIDController m_autoDistancePID;

    //#endregion

    /** Should be called in Drivebase constructor */
    public SwerveAutoAlignment(SwerveOdometry m_odometry) {
      this.m_odometry = m_odometry;

      m_autoAlignPID = new ProfiledPIDController(
        SwerveConstants.kAutoAlignP, 
        SwerveConstants.kAutoAlignI, 
        SwerveConstants.kAutoAlignD, 
        new TrapezoidProfile.Constraints(SwerveConstants.kMaxAngularSpeed, SwerveConstants.kMaxAngularAcceleration)
      );

      m_autoAlignPID.enableContinuousInput(-Math.PI, Math.PI); // angle wrapping
      m_autoAlignPID.setTolerance(SwerveConstants.kAutoAlignTolerance);

      m_autoDistancePID = new ProfiledPIDController(
        SwerveConstants.kAutoDistanceP, 
        SwerveConstants.kAutoDistanceI, 
        SwerveConstants.kAutoDistanceD, 
        new TrapezoidProfile.Constraints(SwerveConstants.kMaxMetersPerSecond, SwerveConstants.kMaxAcceleration)
      );

      m_autoDistancePID.setTolerance(SwerveConstants.kAutoDistanceTolerance);
    }

    /** Resets the auto-align PID for the commands */
    public void setupAutoAlignPID(Translation2d m_targetPoint) {
      Pose2d position = m_odometry.getPose();
      Rotation2d targetHeading = m_targetPoint.minus(position.getTranslation()).getAngle().orElse(new Rotation2d()); // simple fix for Optational<Rotation2d> change
      m_autoAlignPID.reset(position.getRotation().getRadians());
      m_autoAlignPID.setGoal(targetHeading.getRadians()); // this does not need to be run constantly when stop is false (tested)
    }

    /** Calculates the PID output of the current angle to the targeted angle of the robot (should be used as omega input) */
    public double getAutoAlignOutput(Translation2d m_targetPoint, boolean asControllerInput) {
      Pose2d position = m_odometry.getPose();
      Translation2d fieldLocation = position.getTranslation();
      Translation2d vectorBetweenPoints = m_targetPoint.minus(fieldLocation);
      Rotation2d dynamicHeading = vectorBetweenPoints.getAngle().orElse(new Rotation2d()); // simple fix for Optational<Rotation2d> change

      // Second part - convert dynamic heading to be suitable with the drive method
      Rotation2d currentHeading = position.getRotation();
      double pidOutput = m_autoAlignPID.calculate(currentHeading.getRadians(), dynamicHeading.getRadians());
      pidOutput = Math.clamp(pidOutput, -SwerveConstants.kMaxAngularSpeed, SwerveConstants.kMaxAngularSpeed);
      
      // Third part- check if distance from target is valid (to protect from auto-align freaking out)
      double distance = m_targetPoint.getDistance(fieldLocation);
      if (distance < SwerveConstants.kMinAutoAlignDistance) return 0.0;
      
      // Fourth part - normalize PID output between 0.0 - 1.0 to act as a controller if necessary
      if (asControllerInput) return -(pidOutput / SwerveConstants.kMaxAngularSpeed); // normalize and flip for getDriveCommand in RobotContainer
      return pidOutput;
      
    }

    /** Checks if the auto-align command is aligned & is far enough from target */
    public boolean isAutoAligned(Translation2d m_targetPoint) {
      Pose2d position = m_odometry.getPose();
      Translation2d fieldLocation = position.getTranslation();
      double distance = m_targetPoint.getDistance(fieldLocation);

      return m_autoAlignPID.atGoal() && distance >= SwerveConstants.kMinAutoAlignDistance;
    }

    /** Resets the auto-distance PID for the commands */
    public void setupAutoDistancePID(Translation2d m_targetPoint) {
      m_autoDistancePID.reset(m_targetPoint.getDistance(m_odometry.getPose().getTranslation()));
      m_autoDistancePID.setGoal(SwerveConstants.kAutoDistanceTarget);
    }

    /** Calculates the PID output of the current distance to the targeted distance off a certain Translation2d of the robot (should be used as x input, robot relative) */
    public double getAutoDistanceOutput(Translation2d m_targetPoint, boolean asControllerInput) {
      // First part - calculate distance between robot and target
      Pose2d position = m_odometry.getPose();
      Translation2d fieldLocation = position.getTranslation();
      double distance = m_targetPoint.getDistance(fieldLocation);

      // Second part - feed distance into PID
      double pidOutput = m_autoDistancePID.calculate(distance, SwerveConstants.kAutoDistanceTarget);
      pidOutput = Math.clamp(pidOutput, -SwerveConstants.kMaxMetersPerSecond, SwerveConstants.kMaxMetersPerSecond);
      pidOutput = -pidOutput; // negative for some reason i dont remember
      
      // Third part - normalize PID output between 0.0 - 1.0 to act as a controller if necessary
      if (asControllerInput) return -(pidOutput / SwerveConstants.kMaxMetersPerSecond);
      return pidOutput; // negative for some reason i dont remember
    }

  }

  //#region
  /// NOTES:
  /// -  Pathplanner is used to prevent hard-coding autos and makes it much easier on programming
  /// - setupPathPlanner() was copied from PathPlanner Docs
  /// - A lot of Pathplanner code is setting up something called the AutoBuilder which converts paths in the GUI into commands
  /// - NamedCommands are used to bridge Pathplanner GUI to the rest of the code so other subsystems or commands can be triggered by it
  /// - Yes there is another driving method because Pathplanner needs it. The difference with this one is that it takes in a ChassisVelocities object
  /// - We rely on Pathplanner for the initial pose/pose after auto inside of the pose estimator
  /// - Another method for fetching the heading was created because of a bug that happens during an autonomous that is disabled abruptly
  /// - stopAutonomousDrive() was created to another autonomous bug
  ///  * Happens in the simulation field where the robot will continue to move if it was in the auto before disconnection
  ///  * It is placed in the Robot class in autonomousExit() to ensure the robot stops when autonomous is exited in any way
  //#endregion
  public class SwerveAutonomous {

    //#region fields

    private SwerveOdometry m_odometry;

    private boolean m_pathPlannerAvailable = false; 
    private PathConstraints m_pathConstraints = new PathConstraints(
      SwerveConstants.kMaxMetersPerSecond, 
      SwerveConstants.kMaxAcceleration, 
      SwerveConstants.kMaxAngularSpeed, 
      SwerveConstants.kMaxAngularAcceleration, 
      12.0
    );

    //#endregion

    /** Should be called in Drivebase constructor */
    public SwerveAutonomous(SwerveOdometry m_odometry) {
      this.m_odometry = m_odometry;

      setupPathPlanner();
    }

    /** Drives the robot using robot-relative chassis speeds, as required by PathPlanner. */
    private void driveRobotRelative(ChassisVelocities speedsRobotRelative) {
      SwerveModuleVelocity[] moduleStates = m_kinematics.toSwerveModuleVelocities(speedsRobotRelative);

      moduleStates = SwerveDriveKinematics.desaturateWheelVelocities(
        moduleStates,
        SwerveConstants.kMaxMetersPerSecond
      );

      m_frontLeft.setDesiredState(moduleStates[0]);
      m_frontRight.setDesiredState(moduleStates[1]);
      m_backLeft.setDesiredState(moduleStates[2]);
      m_backRight.setDesiredState(moduleStates[3]);

      m_lastRobotRelativeSpeeds = m_kinematics.toChassisVelocities(moduleStates);
    }

    /** Returns the robot-relative chassis speed used by PathPlanner. */
    private ChassisVelocities getRobotVelocity() {
      return m_kinematics.toChassisVelocities(
        new SwerveModuleVelocity[] {
          m_frontLeft.odometry.getState(),
          m_frontRight.odometry.getState(),
          m_backLeft.odometry.getState(),
          m_backRight.odometry.getState()
        }
      );
    }

    /** Setup AutoBuilder for PathPlanner */
    private void setupPathPlanner() {
      // Load the RobotConfig from the GUI settings. You should probably
      // store this in your Constants file
      RobotConfig config;
      try
      {
        config = RobotConfig.fromGUISettings();

        // Configure AutoBuilder last
        AutoBuilder.configure(
            m_odometry::getPose,
            // Robot pose supplier
            m_odometry::reset,
            // Method to reset odometry (will be called if your auto has a starting pose)
            this::getRobotVelocity,
            // ChassisVelocities supplier. MUST BE ROBOT RELATIVE
            (speedsRobotRelative, moduleFeedForwards) -> driveRobotRelative(speedsRobotRelative),
            // Method that will drive the robot given ROBOT RELATIVE ChassisVelocities. Also optionally outputs individual module feedforwards
            new PPHolonomicDriveController(
                // PPHolonomicController is the built in path following controller for holonomic drive trains
                new PIDConstants(SwerveConstants.kTranslationP, SwerveConstants.kTranslationI, SwerveConstants.kTranslationD),
                // Translation PID constants
                new PIDConstants(SwerveConstants.kRotationP, SwerveConstants.kRotationI, SwerveConstants.kRotationD)
                // Rotation PID constants
            ),
            config,
            m_odometry::shouldFlipPathForAlliance,
            SwerveDrivebase.this
            // Reference to this subsystem to set requirements
                            );
        m_pathPlannerAvailable = true;

      } catch (ExceptionInInitializerError e) {
        // PathPlanner can throw this Error while its static RobotConfig Alerts are
        // created. Do not let an optional autonomous library prevent teleop from
        // starting; RobotContainer will omit PathPlanner autos in this state.
        DriverStationErrors.reportError(
            "PathPlanner failed to initialize; autonomous paths are disabled. "
                + "Update the matching PathPlanner/WPILib alpha releases. Cause: "
                + e.getException(),
            false);
        return;
      } catch (Exception e) {
        DriverStationErrors.reportError(
            "PathPlanner failed to initialize; autonomous paths are disabled. Cause: " + e,
            false);
        return;
      }

      //Preload PathPlanner Path finding
      // IF USING CUSTOM PATHFINDER ADD BEFORE THIS LINE
      CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
    }

    /** Whether PathPlanner initialized successfully and PathPlanner autos may be created. */
    public boolean isPathPlannerAvailable() {
      return m_pathPlannerAvailable;
    }

    /** Return Pathplanner auto command */
    public Command getAutonomousCommand(String pathName) {
      // Create a path following command using AutoBuilder. This will also trigger event markers.
      return new PathPlannerAuto(pathName);
    }

    /** Same as getAutonomousCommand() but mirrors the path for the aliance (ex. mirrors right path -> left side) */
    public Command getAutonomousCommandMirrored(String pathName) {
      return new PathPlannerAuto(pathName, true);
    }

    /** Resets odometry based on the starting position of a Pathplanner auto. Useful for when the robot cannot move during auto but still requires a pose. */
    public Command resetPoseFromAuto(String autoName) {
      PathPlannerAuto sourceAuto = new PathPlannerAuto(autoName);

      return Commands.runOnce(() -> {
        Pose2d startingPose = sourceAuto.getStartingPose();

        if (startingPose == null) {
          DriverStationErrors.reportError(
            "PathPlanner auto \"" + autoName + "\" does not have a starting pose.",
            false
          );
          return;
        }

        if (m_odometry.shouldFlipPathForAlliance()) {
          startingPose = FlippingUtil.flipFieldPose(startingPose);
        }

        m_odometry.reset(startingPose);
      }, SwerveDrivebase.this);
    }

    /** Same as resetPoseFromAuto() but mirrors the path for the aliance (ex. mirrors right path -> left side) */
    public Command resetPoseFromAutoMirrored(String autoName) {
      PathPlannerAuto sourceAuto = new PathPlannerAuto(autoName, true);

      return Commands.runOnce(() -> {
        Pose2d startingPose = sourceAuto.getStartingPose();

        if (startingPose == null) {
          DriverStationErrors.reportError(
            "PathPlanner auto \"" + autoName + "\" does not have a starting pose.",
            false
          );
          return;
        }

        if (m_odometry.shouldFlipPathForAlliance()) {
          startingPose = FlippingUtil.flipFieldPose(startingPose);
        }

        m_odometry.reset(startingPose);
      }, SwerveDrivebase.this);
    }

    /** Will stop the robot if an auto is stopped prematurely. (To prevent a bug) SHOULD BE CALLED IN ROBOT.JAVA */
    public void stopAutonomousDrive() {
      driveRobotRelative(new ChassisVelocities());
    }
    
    /** Generate a path from robot to destination on the fly. Can maintain priority of the subsystem if chosen to (will release priority be default). Hogging will also apply x-lock at the end of the path */
    public Command pathFindToPose(Pose2d poseBlueRelative, Supplier<Boolean> flipForAlliance, boolean hogSubsystem) {
      if (!isPathPlannerAvailable()) {
        return Commands.idle(SwerveDrivebase.this)
          .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING);
      }

      Command command = Commands.defer(() -> {
        Command deferredCommand = AutoBuilder.pathfindToPose(
          poseBlueRelative, m_pathConstraints);

        if (flipForAlliance.get()) {
          deferredCommand = AutoBuilder.pathfindToPoseFlipped(
            poseBlueRelative, m_pathConstraints);
        }

        return deferredCommand;
      }, Set.of(SwerveDrivebase.this));

      if (hogSubsystem)
        command = command
          .andThen(applyXLock())
          .andThen(Commands.idle(SwerveDrivebase.this))
          .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING);

      return command;
      
    }

  }

  //#region
  /// NOTES:
  /// - Uses Tunables to dynamicall change the PIDs of the drivebase
  /// - Will only update PID when value has changed
  //#endregion
  public class SwerveDynamicTuning {

    //#region fields

    private SwerveAutoAlignment m_autoAlignment;

    private TunableDouble m_pDriveTunable = Tunables.addDouble("Swerve/PID Constants/Drive P", SwerveConstants.kDriveP); 
    private TunableDouble m_vDriveTunable = Tunables.addDouble("Swerve/PID Constants/Drive V (feed forward)", SwerveConstants.kDriveV);
    private TunableDouble m_pTurnTunable = Tunables.addDouble("Swerve/PID Constants/Turn P", SwerveConstants.kTurnP);
    private TunableDouble m_dTurnTunable = Tunables.addDouble("Swerve/PID Constants/Turn D", SwerveConstants.kTurnD);
    private TunableDouble m_pAutoAlignTunable = Tunables.addDouble("Swerve/PID Constants/Auto-align P", SwerveConstants.kAutoAlignP);
    private TunableDouble m_iAutoAlignTunable = Tunables.addDouble("Swerve/PID Constants/Auto-align I", SwerveConstants.kAutoAlignI);
    private TunableDouble m_dAutoAlignTunable = Tunables.addDouble("Swerve/PID Constants/Auto-align D", SwerveConstants.kAutoAlignD);
    private TunableDouble m_pAutoDistanceTunable = Tunables.addDouble("Swerve/PID Constants/Auto-distance P", SwerveConstants.kAutoDistanceP);
    private TunableDouble m_iAutoDistanceTunable = Tunables.addDouble("Swerve/PID Constants/Auto-distance I", SwerveConstants.kAutoDistanceI);
    private TunableDouble m_dAutoDistanceTunable = Tunables.addDouble("Swerve/PID Constants/Auto-distance D", SwerveConstants.kAutoDistanceD);

    private double m_lastDriveP = SwerveConstants.kDriveP; 
    private double m_lastDriveV = SwerveConstants.kDriveV;
    private double m_lastTurnP = SwerveConstants.kTurnP;
    private double m_lastTurnD = SwerveConstants.kTurnD;
    private double m_lastAutoAlignP = SwerveConstants.kAutoAlignP;
    private double m_lastAutoAlignI = SwerveConstants.kAutoAlignI;
    private double m_lastAutoAlignD = SwerveConstants.kAutoAlignD;
    private double m_lastAutoDistanceP = SwerveConstants.kAutoDistanceP;
    private double m_lastAutoDistanceI = SwerveConstants.kAutoDistanceI;
    private double m_lastAutoDistanceD = SwerveConstants.kAutoDistanceD;

    //#endregion

    /** Should be called in Drivebase constructor */
    public SwerveDynamicTuning(SwerveAutoAlignment m_autoAlignment) {
      this.m_autoAlignment = m_autoAlignment;
    }

    /** Dynamically tune the PID controllers of the drivebase */
    public void tunePIDControllers () {
      double driveP = m_pDriveTunable.get(); 
      double driveV = m_vDriveTunable.get(); 
      double turnP = m_pTurnTunable.get(); 
      double turnD = m_dTurnTunable.get(); 
      double autoAlignP = m_pAutoAlignTunable.get(); 
      double autoAilgnI = m_iAutoAlignTunable.get(); 
      double autoAlignD = m_dAutoAlignTunable.get(); 
      double autoDistanceP = m_pAutoDistanceTunable.get(); 
      double autoDistanceI = m_iAutoDistanceTunable.get(); 
      double autoDistanceD = m_dAutoDistanceTunable.get(); 

      if (driveP != m_lastDriveP || driveV != m_lastDriveV) { 
        m_frontLeft.dynamicTuning.configDrivePID(driveP, driveV);
        m_frontRight.dynamicTuning.configDrivePID(driveP, driveV);
        m_backLeft.dynamicTuning.configDrivePID(driveP, driveV);
        m_backRight.dynamicTuning.configDrivePID(driveP, driveV);

        m_lastDriveP = driveP;
        m_lastDriveV = driveV;
      }

      if (turnP != m_lastTurnP || turnD != m_lastTurnD) { 
        m_frontLeft.dynamicTuning.configTurnPID(turnP, turnD);
        m_frontRight.dynamicTuning.configTurnPID(turnP, turnD);
        m_backLeft.dynamicTuning.configTurnPID(turnP, turnD);
        m_backRight.dynamicTuning.configTurnPID(turnP, turnD);

        m_lastTurnP = turnP;
        m_lastTurnD = turnD;
      }

      if (autoAlignP != m_lastAutoAlignP || autoAilgnI != m_lastAutoAlignI || autoAlignD != m_lastAutoAlignD) { 
        m_autoAlignment.m_autoAlignPID.setP(autoAlignP);
        m_autoAlignment.m_autoAlignPID.setI(autoAilgnI);
        m_autoAlignment.m_autoAlignPID.setD(autoAlignD);

        m_lastAutoAlignP = autoAlignP;
        m_lastAutoAlignI = autoAilgnI;
        m_lastAutoAlignD = autoAlignD;
      }

      if (m_lastAutoDistanceP != autoDistanceP || m_lastAutoDistanceI != autoDistanceI || m_lastAutoDistanceD != autoDistanceD) { 
        m_autoAlignment.m_autoDistancePID.setP(autoDistanceP);
        m_autoAlignment.m_autoDistancePID.setI(autoDistanceI);
        m_autoAlignment.m_autoDistancePID.setD(autoDistanceD);

        m_lastAutoDistanceP = autoDistanceP;
        m_lastAutoDistanceI = autoDistanceI;
        m_lastAutoDistanceD = autoDistanceD;
      }
    }

  }

}

//#region
/// NOTES: 
/// - The drivebase controls each module by setting a desired state for it to follow 
/// - Each swerve module actually uses both an absolute encoder and relative encoder 
///    * The absolute encoder is used as the known origin for the relative encoder
///    * The relative encoder is the main encoder as it works faster and better for when the robot is driving
//#endregion
class SwerveModule {

    private TalonFX m_driveMotor; 
    private TalonFX m_turnMotor; 
    private CANcoder m_CANcoder;
    private VelocityVoltage m_driveRequest;
    private PositionVoltage m_turnRequest;
    private SwerveModuleVelocity m_desiredState = new SwerveModuleVelocity();

    public ModuleSimulation simulation;
    public ModuleOdometry odometry;
    public ModuleDynamicTuning dynamicTuning;

    /** Creates a swerve module and applies the starting hardware configuration. */
    public SwerveModule(int driveMotorPort, int turnMotorPort, int CANCoderPort, double magnetOffset) {
        m_driveMotor = new TalonFX(driveMotorPort, new CANBus(SwerveConstants.kCANBus));
        m_turnMotor  = new TalonFX(turnMotorPort, new CANBus(SwerveConstants.kCANBus));
        m_CANcoder = new CANcoder(CANCoderPort, new CANBus(SwerveConstants.kCANBus));

        simulation = new ModuleSimulation(); 
        odometry = new ModuleOdometry(simulation); // should be declared here before encoders but after motor declaration
        dynamicTuning = new ModuleDynamicTuning();
        
        m_driveRequest = new VelocityVoltage(0);
        m_turnRequest = new PositionVoltage(0);

        configMotors(CANCoderPort);
        zeroDriveEncoder();
        configMagnets(-magnetOffset);


    }

    /** Sets the target wheel speed and angle for this module. */
    public void setDesiredState(SwerveModuleVelocity targetState) {
        Rotation2d currentRotation = Rotation2d.fromRotations(getTurnEncoderValueRotations());
        SwerveModuleVelocity optimizedTargetState = targetState.optimize(currentRotation);

        m_driveMotor.setControl(m_driveRequest.withVelocity(optimizedTargetState.velocity));
        m_turnMotor.setControl(m_turnRequest.withPosition(optimizedTargetState.angle.getRotations()));

        m_desiredState = optimizedTargetState; 
    }

    /** Applies the absolute encoder magnet offset in rotations. */
    private void configMagnets(double kCANCoderMagnetOffset) {
        m_CANcoder.getConfigurator().apply(SwerveConfigs.magnetConfigs.withMagnetOffset(kCANCoderMagnetOffset));
    }

    /** Applies the drive and turn motor configurations, including the remote CANcoder feedback ID. */
    private void configMotors(int CANCoderID) {
        m_driveMotor.getConfigurator().apply(SwerveConfigs.driveConfigs);
        m_turnMotor.getConfigurator().apply(SwerveConfigs.turnConfigs);
        m_turnMotor.getConfigurator().apply(SwerveConfigs.turnConfigs.Feedback.withFeedbackRemoteSensorID(CANCoderID));
    }

    /** Returns the current turn encoder position in rotations. */
    private double getTurnEncoderValueRotations() {
        if (RobotBase.isSimulation()) return simulation.m_turnPosition.getRotations();
        return odometry.m_turnPositionSignal.getValueAsDouble();
    }

    /** Resets the drive encoder distance to zero. */
    private void zeroDriveEncoder() {
        if (RobotBase.isSimulation()) simulation.m_driveDistanceMeters = 0.0;
        m_driveMotor.setPosition(0);
    }

    /** Logs key encoder and target values for this module to SmartDashboard. */
    public void logData(String motor){
        Telemetry.log("Swerve/" + motor + " CANcoder", m_CANcoder.getAbsolutePosition().getValueAsDouble());
        Telemetry.log("Swerve/" + motor + " actual turn position", getTurnEncoderValueRotations());
        Telemetry.log("Swerve/" + motor + " desired turn position", m_desiredState.angle.getRotations());
    }





    //#region
    /// NOTES:
    /// - The purpose of these methods are to return the data from each module so it can be fed into the pose estimator
    /// - StatusSignal<T>s are used to return module data over the motors returning them directly for tracking the timestamp between updates (better for odometry)
    ///    * They cache their data as well for less memory usage (I think) instead of repeatedly getting data from the motors
    //#endregion
    public class ModuleOdometry {

      //#region fields

      private ModuleSimulation m_simulation;

      public StatusSignal<Angle> m_drivePositionSignal; 
      public StatusSignal<AngularVelocity> m_driveVelocitySignal;
      public StatusSignal<Angle> m_turnPositionSignal;

      //#endregion

      /** Should be called in Module constructor */
      public ModuleOdometry(ModuleSimulation m_simulation) {
        this.m_simulation = m_simulation;
        m_drivePositionSignal = m_driveMotor.getPosition();
        m_driveVelocitySignal = m_driveMotor.getVelocity();
        m_turnPositionSignal = m_turnMotor.getPosition();
      }

      /** Returns the current drive velocity in meters per second. */
      private double getDriveVelocityMetersPerSecond() {
          if (RobotBase.isSimulation()) return m_simulation.m_driveVelocityPerSecond;
          return m_driveVelocitySignal.getValueAsDouble();
      }

      /** Returns the total drive distance traveled in meters. */
      public double getDriveDistance() {
          if (RobotBase.isSimulation()) return m_simulation.m_driveDistanceMeters;
          return m_drivePositionSignal.getValueAsDouble();
      }

      /** Returns the module position used for swerve odometry. */
      public SwerveModulePosition getPosition() {
          return new SwerveModulePosition(getDriveDistance(), Rotation2d.fromRotations(getTurnEncoderValueRotations()));
      }

      /** Returns the module state used for kinematics and telemetry. */
      public SwerveModuleVelocity getState() {
          return new SwerveModuleVelocity(getDriveVelocityMetersPerSecond(), Rotation2d.fromRotations(getTurnEncoderValueRotations()));
      }

      /** Returns the timstamp of the drive position status signal. */
      public double getTimestampSeconds() {
          return m_drivePositionSignal.getTimestamp().getTime();
      }

    }

    //#region
    /// NOTES:
    /// - Simulatting the robot means keeping track of fake/not real information of each swerve module, including turn position, distance, and velocity
    /// - A few methods may start with a conditional that checks if simulation is active, and then will return the "fake" value if so
    /// - update() is the main method for updating the all of the values based on the desired positioning of the module
    /// - The best way to think of simulation is that it is the ideal movement based on the fact that it uses the desired position object (and represents it)
    //#endregion
    public class ModuleSimulation {

      //#region fields

      public double m_driveDistanceMeters = 0.0; 
      public double m_driveVelocityPerSecond = 0.0;
      public Rotation2d m_turnPosition = new Rotation2d();

      //#endregion

      /** Should be called in Module constructor */
      public ModuleSimulation() {}

      /** Updates the simulated module position and velocity over the given loop delay. */
      public void update(double delay) {
        m_driveVelocityPerSecond = m_desiredState.velocity;
        m_turnPosition = m_desiredState.angle;
        m_driveDistanceMeters += m_driveVelocityPerSecond * delay;
      }

    }

    //#region
    /// NOTES:
    /// - Uses Slot0Config a.k.a. built in PID of TalonFX
    //#endregion
    public class ModuleDynamicTuning {

      /** Should be called in Module constructor */
      public ModuleDynamicTuning () {}

      /** Updates the drive motor PID and feedforward constants. */
      public void configDrivePID(double kP, double kV){
          Slot0Configs m_driveConfig = new Slot0Configs();
          m_driveConfig.kP = kP;
          m_driveConfig.kV = kV;
          m_driveMotor.getConfigurator().apply(m_driveConfig);
      }

      /** Updates the turn motor PID constants. */
      public void configTurnPID(double kP, double kD){ 
          Slot0Configs m_turnConfig = new Slot0Configs();
          m_turnConfig.kP = kP;
          m_turnConfig.kD = kD;
          m_turnMotor.getConfigurator().apply(m_turnConfig);
      }

    }

}

//#region
/// NOTES:
/// - Flexible to accept multiple Limelight cameras
/// - As of now, only used for the drivebase pose estimator
//#endregion
class Vision {
  
  private List<Limelight> m_cameras;

  /** Adds cameras and sets configs for MegaTag2  */
  public Vision(Limelight... m_cameras) {
    this.m_cameras = List.of(m_cameras);

    for (var camera : m_cameras) {
      camera
        .withPoseEstimateConfig_MT2(VisionConfigs.mt2Config)
        .withTelemetry(true);
    }
  }

  /** Updates pose estimator with estimated poses from all cameras w/ pose rejection */
  public void updatePoseWithVision(SwerveDrivePoseEstimator m_poseEstimator, double fieldRelativeYawDeg) {
    Limelight.setSharedRobotOrientation(fieldRelativeYawDeg); 

    for (var camera : m_cameras) {
      camera.getLatestResults();

      for (var estimate : camera.readAcceptedPoseEstimates(PoseEstimateType.MT2_WPIBLUE)) {
        m_poseEstimator.addVisionMeasurement(estimate.pose, estimate.timestampSeconds, estimate.stdDevs);
      }

    }
  }

  /** Checks to see if the yaw rate is under a certain speed to make sure estimated poses are accurate */
  public boolean isYawRateValid(double yawRate) {
    return Math.abs(yawRate) <= VisionConstants.kMaxViableGyroRate;
  }

  /** Fetches a camera by name, may not be present if typed in wrong, etc */
  public Optional<Limelight> getCamera(String name) {
    Optional<Limelight> desiredCamera = Optional.empty();

    for (var camera : m_cameras) {
      if (camera.getName() == name) {
        desiredCamera = Optional.of(camera);
        break;
      }
    }

    if (desiredCamera.isEmpty()) {
      DriverStationErrors.reportError(
            "Camera does not exist. ",
            false);
    }

    return desiredCamera;
  }

}
