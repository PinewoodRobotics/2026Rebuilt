package frc.robot.subsystem;

import static frc.robot.constant.DashConstants.kClockRunningGraceS;
import static frc.robot.constant.DashConstants.kEndWindowS;
import static frc.robot.constant.DashConstants.kFaultMaxS;
import static frc.robot.constant.DashConstants.kGapGraceS;
import static frc.robot.constant.DashConstants.kHoldMatchS;
import static frc.robot.constant.DashConstants.kHoldPracticeS;
import static frc.robot.constant.DashConstants.kStartupWaitS;

import java.util.Optional;

import org.wpilib.hardware.hal.RobotMode;

import frc.robot.util.dash.DashClock;
import frc.robot.util.dash.DashState.Drive;

public class DriveStateCalculator {
  public record Inputs(
      double nowS,
      boolean dsAttached,
      boolean enabled,
      RobotMode mode,
      boolean eStopped,
      double matchTimeS,
      boolean aiDriving) {
  }

  public record Outputs(Optional<Drive> drive, DashClock clock) {
  }

  private final boolean fsdCapable;

  private double startS = Double.NaN;
  private boolean started;
  private Drive prev;
  private double holdUntilS;
  private double faultSinceS;
  private double teleopWithoutUsSinceS = Double.NaN;

  private double matchTimeS = -1;
  private double lastMatchTimeChangeS = Double.NEGATIVE_INFINITY;

  public DriveStateCalculator(boolean fsdCapable) {
    this.fsdCapable = fsdCapable;
  }

  public Outputs update(Inputs in) {
    if (Double.isNaN(startS)) {
      startS = in.nowS();
    }
    if (in.dsAttached()) {
      if (in.matchTimeS() != matchTimeS) {
        lastMatchTimeChangeS = in.nowS();
      }
      matchTimeS = in.matchTimeS();
    }

    prev = nextDrive(in);
    started |= in.dsAttached() || in.nowS() - startS >= kStartupWaitS;

    return new Outputs(started ? Optional.of(prev) : Optional.empty(), clock(in));
  }

  private boolean clockKnown() {
    return matchTimeS >= 0;
  }

  private Drive nextDrive(Inputs in) {
    double now = in.nowS();

    if (in.eStopped()) {
      return Drive.ESTOP;
    }
    if (in.enabled()) {
      teleopWithoutUsSinceS = Double.NaN;
      if (in.mode() == RobotMode.UTILITY) {
        return Drive.TEST;
      }
      if (in.mode() == RobotMode.AUTONOMOUS) {
        return Drive.AUTO;
      }
      return fsdCapable && in.aiDriving() ? Drive.FSD : Drive.HUMAN;
    }

    if (prev == Drive.AUTO) {
      holdUntilS = now + (clockKnown() ? kHoldMatchS : kHoldPracticeS);
      return Drive.HOLD;
    }
    if (prev == Drive.HUMAN || prev == Drive.FSD) {
      if (clockKnown() && matchTimeS > kEndWindowS) {
        faultSinceS = now;
        return Drive.FAULT;
      }
      if (clockKnown()) {
        return Drive.PARKED;
      }
      holdUntilS = now + kHoldPracticeS;
      return Drive.HOLD;
    }
    if (prev == Drive.HOLD) {
      boolean teleopRunningWithoutUs = in.dsAttached() && in.mode() == RobotMode.TELEOPERATED
          && clockKnown() && matchTimeS > kEndWindowS;
      if (!teleopRunningWithoutUs) {
        teleopWithoutUsSinceS = Double.NaN;
      } else if (Double.isNaN(teleopWithoutUsSinceS)) {
        teleopWithoutUsSinceS = now;
      }
      if (teleopRunningWithoutUs && now - teleopWithoutUsSinceS >= kGapGraceS) {
        teleopWithoutUsSinceS = Double.NaN;
        faultSinceS = now;
        return Drive.FAULT;
      }
      return now >= holdUntilS ? Drive.PARKED : Drive.HOLD;
    }
    if (prev == Drive.FAULT) {
      if (in.dsAttached() && (!clockKnown() || matchTimeS <= 0)) {
        return Drive.PARKED;
      }
      return now - faultSinceS >= kFaultMaxS ? Drive.PARKED : Drive.FAULT;
    }
    return Drive.PARKED;
  }

  private DashClock clock(Inputs in) {
    if (!clockKnown()) {
      return DashClock.kNone;
    }
    DashClock.Period period = switch (in.mode()) {
      case AUTONOMOUS -> DashClock.Period.AUTO;
      case TELEOPERATED -> DashClock.Period.TELEOP;
      default -> DashClock.Period.NONE;
    };
    boolean running = in.enabled() || in.nowS() - lastMatchTimeChangeS < kClockRunningGraceS;
    int remainingS = (int) Math.min(Math.ceil(matchTimeS), DashClock.kNoClock - 1);
    return new DashClock(period, running, remainingS);
  }
}
