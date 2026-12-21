package frc.robot.subsystem;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Optional;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.RobotMode;

import frc.robot.util.dash.DashClock;
import frc.robot.util.dash.DashState.Drive;

class DriveStateCalculatorTest {
  private static final double kLoopS = 0.02;

  private DriveStateCalculator calculator = new DriveStateCalculator(false);
  private double now;
  private boolean ds = true;
  private boolean enabled;
  private RobotMode mode = RobotMode.TELEOPERATED;
  private boolean eStopped;
  private double matchTime = -1;
  private boolean aiDriving;
  private DriveStateCalculator.Outputs last;

  private Drive run(double seconds) {
    double end = now + seconds;
    do {
      last = calculator.update(new DriveStateCalculator.Inputs(now, ds, enabled, mode, eStopped, matchTime, aiDriving));
      now += kLoopS;
    } while (now < end);
    return last.drive().orElseThrow();
  }

  private Drive runMatch(double seconds) {
    double end = now + seconds;
    Drive drive;
    do {
      drive = run(kLoopS);
      if (enabled) {
        matchTime = Math.max(0, matchTime - kLoopS);
      }
    } while (now < end);
    return drive;
  }

  @Test
  void waitsForTheDriverStationBeforeTheFirstState() {
    ds = false;
    last = calculator.update(new DriveStateCalculator.Inputs(0, false, false, mode, false, -1, false));
    assertEquals(Optional.empty(), last.drive());
    now = 1.0;
    assertEquals(Optional.empty(),
        calculator.update(new DriveStateCalculator.Inputs(now, false, false, mode, false, -1, false)).drive());
    now = 2.0;
    assertEquals(Optional.of(Drive.PARKED),
        calculator.update(new DriveStateCalculator.Inputs(now, false, false, mode, false, -1, false)).drive());
  }

  @Test
  void fullFieldMatch() {
    mode = RobotMode.AUTONOMOUS;
    assertEquals(Drive.PARKED, run(1));

    enabled = true;
    matchTime = 15;
    assertEquals(Drive.AUTO, runMatch(15));

    enabled = false;
    mode = RobotMode.TELEOPERATED;
    matchTime = 135;
    assertEquals(Drive.HOLD, run(3));

    enabled = true;
    assertEquals(Drive.HUMAN, runMatch(134.5));

    enabled = false;
    assertEquals(Drive.PARKED, run(0.1));
  }

  @Test
  void midMatchDisableIsAFaultUntilReenabledOrTheMatchEnds() {
    enabled = true;
    matchTime = 100;
    assertEquals(Drive.HUMAN, run(1));

    enabled = false;
    assertEquals(Drive.FAULT, run(1));

    enabled = true;
    assertEquals(Drive.HUMAN, run(0.1));

    enabled = false;
    assertEquals(Drive.FAULT, run(1));
    matchTime = 0;
    assertEquals(Drive.PARKED, run(0.1));
  }

  @Test
  void robotDeadFromAutoBecomesAFaultOnceTeleopRunsWithoutIt() {
    mode = RobotMode.AUTONOMOUS;
    enabled = true;
    matchTime = 15;
    run(1);

    enabled = false;
    mode = RobotMode.TELEOPERATED;
    matchTime = 120;
    assertEquals(Drive.HOLD, run(4.9));
    assertEquals(Drive.FAULT, run(0.2));
  }

  @Test
  void practiceDisableHoldsThenParks() {
    enabled = true;
    assertEquals(Drive.HUMAN, run(1));

    enabled = false;
    assertEquals(Drive.HOLD, run(4.9));
    assertEquals(Drive.PARKED, run(0.2));
  }

  @Test
  void quickPracticeDisableAndReenableNeverParks() {
    enabled = true;
    run(1);
    enabled = false;
    assertEquals(Drive.HOLD, run(1));
    enabled = true;
    assertEquals(Drive.HUMAN, run(0.1));
  }

  @Test
  void utilityModeIsTestAndParksWhenDisabled() {
    mode = RobotMode.UTILITY;
    enabled = true;
    assertEquals(Drive.TEST, run(1));
    enabled = false;
    assertEquals(Drive.PARKED, run(0.1));
  }

  @Test
  void eStopWinsOverEverything() {
    enabled = true;
    run(1);
    eStopped = true;
    enabled = false;
    assertEquals(Drive.ESTOP, run(0.1));
  }

  @Test
  void driverStationDropMidMatchIsAFault() {
    enabled = true;
    matchTime = 60;
    run(1);
    enabled = false;
    ds = false;
    matchTime = -1;
    assertEquals(Drive.FAULT, run(10));
    ds = true;
    assertEquals(Drive.PARKED, run(0.1));
  }

  @Test
  void clockTicksFromTheDriverStationMatchTime() {
    matchTime = 14.3;
    mode = RobotMode.AUTONOMOUS;
    enabled = true;
    run(0.1);
    assertEquals(new DashClock(DashClock.Period.AUTO, true, 15), last.clock());

    enabled = false;
    run(2);
    assertFalse(last.clock().running());

    matchTime = -1;
    run(0.1);
    assertEquals(DashClock.kNone, last.clock());
  }

  @Test
  void clockKeepsRunningBrieflyWhileTheMatchTimeMovesDisabled() {
    mode = RobotMode.TELEOPERATED;
    matchTime = 135;
    run(0.1);
    matchTime = 134;
    run(0.5);
    assertTrue(last.clock().running());
  }

  @Test
  void neverSendsFsdWithoutTheFsdCapability() {
    enabled = true;
    aiDriving = true;
    assertEquals(Drive.HUMAN, run(1));
  }

  @Test
  void sendsFsdOnlyWithTheFsdCapability() {
    calculator = new DriveStateCalculator(true);
    enabled = true;
    aiDriving = true;
    assertEquals(Drive.FSD, run(1));

    aiDriving = false;
    assertEquals(Drive.HUMAN, run(0.1));
  }
}
