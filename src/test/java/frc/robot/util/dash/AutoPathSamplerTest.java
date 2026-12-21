package frc.robot.util.dash;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.util.DriveFeedforwards;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import frc.robot.util.dash.DashState.Drive;

class AutoPathSamplerTest {
  private static PathPlannerTrajectory straightLine(double seconds) {
    List<PathPlannerTrajectoryState> states = new ArrayList<>();
    for (int i = 0; i <= 100; i++) {
      PathPlannerTrajectoryState state = new PathPlannerTrajectoryState();
      state.timeSeconds = seconds * i / 100.0;
      state.pose = new Pose2d(state.timeSeconds, 0, Rotation2d.ZERO);
      state.heading = Rotation2d.ZERO;
      state.fieldSpeeds = new ChassisVelocities(1, 0, 0);
      state.linearVelocity = 1;
      state.feedforwards = DriveFeedforwards.zeros(4);
      states.add(state);
    }
    return new PathPlannerTrajectory(states);
  }

  @Test
  void sendsNothingWithoutATrajectory() {
    assertEquals(0, new AutoPathSampler().sample(1.0).length);
  }

  @Test
  void sendsTheNextThreeSecondsAtFifthSecondSpacing() {
    AutoPathSampler sampler = new AutoPathSampler();
    sampler.start(straightLine(10.0), 100.0);

    DashPathPoint[] points = sampler.sample(101.0);

    assertEquals(16, points.length);
    for (int k = 0; k < points.length; k++) {
      assertEquals(1.0 + 0.2 * k, points[k].x(), 0.02);
    }
  }

  @Test
  void endsWhereTheTrajectoryStops() {
    AutoPathSampler sampler = new AutoPathSampler();
    sampler.start(straightLine(2.0), 0.0);

    DashPathPoint[] points = sampler.sample(1.5);

    assertEquals(4, points.length);
    assertEquals(2.0, points[points.length - 1].x(), 1e-4);
  }

  @Test
  void stopsSending() {
    AutoPathSampler sampler = new AutoPathSampler();
    sampler.start(straightLine(2.0), 0.0);
    sampler.stop();

    assertEquals(0, sampler.sample(0.5).length);
  }

  @Test
  void publishesAtTenHertzWhileAutoFollowsAPath() {
    AutoPathSampler sampler = new AutoPathSampler();
    sampler.start(straightLine(10.0), 0.0);

    int published = 0;
    for (int loop = 0; loop < 50; loop++) {
      if (sampler.poll(loop * 0.02, Drive.AUTO).isPresent()) {
        published++;
      }
    }

    assertEquals(11, published);
  }

  @Test
  void endsWithAnEmptyPathOnceAutoEnds() {
    AutoPathSampler sampler = new AutoPathSampler();
    sampler.start(straightLine(10.0), 0.0);
    assertEquals(16, sampler.poll(0.0, Drive.AUTO).orElseThrow().length);

    assertEquals(0, sampler.poll(0.02, Drive.HOLD).orElseThrow().length);
    for (int loop = 2; loop < 50; loop++) {
      assertTrue(sampler.poll(loop * 0.02, Drive.HUMAN).isEmpty());
    }
  }

  @Test
  void endsWithAnEmptyPathWhenThePathFinishes() {
    AutoPathSampler sampler = new AutoPathSampler();
    sampler.start(straightLine(2.0), 0.0);
    sampler.poll(0.0, Drive.AUTO);

    sampler.stop();

    assertEquals(0, sampler.poll(0.02, Drive.AUTO).orElseThrow().length);
  }

  @Test
  void sendsOneEmptyPathWhenAutoAndThePathEndTogether() {
    AutoPathSampler sampler = new AutoPathSampler();
    sampler.start(straightLine(10.0), 0.0);
    sampler.poll(0.0, Drive.AUTO);

    assertEquals(0, sampler.poll(0.02, Drive.HOLD).orElseThrow().length);
    sampler.stop();

    assertTrue(sampler.poll(0.04, Drive.HOLD).isEmpty());
  }
}
