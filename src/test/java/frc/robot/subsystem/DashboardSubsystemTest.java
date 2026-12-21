package frc.robot.subsystem;

import static frc.robot.constant.DashConstants.kCmdTopic;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringArraySubscriber;

class DashboardSubsystemTest {
  @Test
  void commandSubscriberQueuesEveryIdenticalValue() {
    NetworkTableInstance nt = NetworkTableInstance.create();
    try (StringArraySubscriber sub = DashboardSubsystem.subscribeCommands(nt);
        StringArrayPublisher pub = nt.getStringArrayTopic(kCmdTopic).publish(PubSubOption.KEEP_DUPLICATES)) {
      String[] cmd = {"1", "2", "auto.select", "x"};
      for (int i = 0; i < 5; i++) {
        pub.set(cmd);
      }

      String[][] queued = sub.readQueueValues();
      assertEquals(5, queued.length);
      for (String[] value : queued) {
        assertArrayEquals(cmd, value);
      }
    } finally {
      nt.close();
    }
  }
}
