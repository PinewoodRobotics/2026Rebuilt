package frc.robot.util.dash;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.Test;

import frc.robot.constant.DashConstants;

class DashHelloTest {
  @Test
  void helloMatchesTheGoldenValueWithoutCapabilities() {
    assertArrayEquals(new long[] { 1, 0, 2027, 0, 123456789, 0 }, DashHello.value(123456789));
  }

  @Test
  void capsDeclaresOnlyWhatTheRobotCanDo() {
    long[] hello = DashHello.value(42);

    assertEquals(6, hello.length);
    assertEquals(DashConstants.kCaps, hello[5]);
    assertEquals(0, hello[5] & ~DashConstants.kCapFsd);
    assertFalse(DashHello.hasCapability(DashConstants.kCapFsd));
  }
}
