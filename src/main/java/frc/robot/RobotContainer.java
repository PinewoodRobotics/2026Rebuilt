package frc.robot;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import frc.robot.command.SwerveMoveTeleop;
import frc.robot.constant.BotConstants;
import frc.robot.hardware.UnifiedGyro;
import frc.robot.subsystem.GlobalPosition;
import frc.robot.subsystem.LightsSubsystem;
import frc.robot.subsystem.OdometrySubsystem;
import frc.robot.subsystem.PathPlannerSubsystem;
import frc.robot.subsystem.SwerveSubsystem;
import frc.robot.subsystem.VisionSubsystem;
import pwrup.frc.core.controller.FlightModule;
import pwrup.frc.core.controller.FlightStick;
import pwrup.frc.core.controller.OperatorPanel;

public class RobotContainer {
  final OperatorPanel m_operatorPanel = new OperatorPanel(1);
  final FlightStick m_leftFlightStick = new FlightStick(2);
  final FlightStick m_rightFlightStick = new FlightStick(3);
  final FlightModule m_flightModule = new FlightModule(
      m_leftFlightStick,
      m_rightFlightStick);

  public RobotContainer() {
    GlobalPosition.GetInstance();

    UnifiedGyro.GetInstance();
    OdometrySubsystem.GetInstance(UnifiedGyro.GetInstance());
    SwerveSubsystem.GetInstance(UnifiedGyro.GetInstance());
    VisionSubsystem.GetInstance();

    LightsSubsystem.GetInstance();

    // Preload PathPlanner before mode transitions to avoid first-enable auto hitch.
    PathPlannerSubsystem.GetInstance();

    setSwerveCommands();

    BotConstants.SetAlliance();
  }

  private void setSwerveCommands() {
    SwerveSubsystem swerveSubsystem = SwerveSubsystem.GetInstance();

    swerveSubsystem.setDefaultCommand(new SwerveMoveTeleop(swerveSubsystem, m_flightModule));

    m_rightFlightStick
        .B5()
        .onTrue(swerveSubsystem.runOnce(() -> {
          swerveSubsystem.resetDriverRelative();
        }));

    m_rightFlightStick
        .B6()
        .onTrue(swerveSubsystem.runOnce(() -> {
          swerveSubsystem.resetDriverRelative(new Rotation2d());
        }));

    m_operatorPanel.blackButton().onTrue(new InstantCommand(() -> {
      var odometry = OdometrySubsystem.GetInstance();
      boolean isRed = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
      Rotation2d awayFromDriverStation = isRed ? Rotation2d.k180deg : Rotation2d.ZERO;
      odometry.resetPose(new Pose2d(odometry.getPose().getTranslation(), awayFromDriverStation));
    }));
  }

  public Command getAutonomousCommand() {
    return PathPlannerSubsystem.GetInstance().getAndInitAutoCommand(false);
  }

  public void onAnyModeStart() {
    BotConstants.SetAlliance();
  }
}
