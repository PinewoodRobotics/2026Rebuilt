package frc.robot.command;

import org.pwrup.util.Vec2;

import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.Command;
import frc.robot.constant.BotConstants;
import frc.robot.constant.ControllerConstants;
import frc.robot.subsystem.SwerveSubsystem;
import frc.robot.util.LocalMath;
import pwrup.frc.core.controller.FlightModule;

public class SwerveMoveTeleop extends Command {

  private final SwerveSubsystem m_swerveSubsystem;
  private final FlightModule controller;

  public SwerveMoveTeleop(SwerveSubsystem swerveSubsystem, FlightModule controller) {
    this.m_swerveSubsystem = swerveSubsystem;
    this.controller = controller;
    addRequirements(m_swerveSubsystem);
  }

  @Override
  public void execute() {
    double multi = (BotConstants.alliance == Alliance.RED ? -1 : 1);
    double rawR = LocalMath.deadband(
        controller.leftFlightStick.getJoystickRotation(),
        ControllerConstants.kRotDeadband,
        ControllerConstants.kRotMinValue);

    double rawX = LocalMath.deadband(
        controller.rightFlightStick.getJoystickX() * multi,
        ControllerConstants.kXSpeedDeadband,
        ControllerConstants.kXSpeedMinValue);

    double rawY = LocalMath.deadband(
        controller.rightFlightStick.getJoystickY() * multi,
        ControllerConstants.kYSpeedDeadband,
        ControllerConstants.kYSpeedMinValue);

    var velocity = SwerveSubsystem.fromPercentToVelocity(new Vec2(rawX, rawY), rawR);
    m_swerveSubsystem.drive(velocity, SwerveSubsystem.DriveType.FIELD_RELATIVE);
  }

  @Override
  public void end(boolean interrupted) {
    m_swerveSubsystem.stop();
  }
}
