package frc.robot.util.dash;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.HexFormat;

import org.junit.jupiter.api.Test;
import org.wpilib.util.struct.Struct;

import frc.robot.util.dash.DashState.AllianceColor;
import frc.robot.util.dash.DashState.Drive;

class DashStructsTest {
  private static <T> byte[] pack(Struct<T> struct, T value) {
    ByteBuffer bb = ByteBuffer.allocate(struct.getSize()).order(ByteOrder.LITTLE_ENDIAN);
    struct.pack(bb, value);
    assertEquals(struct.getSize(), bb.position());
    return bb.array();
  }

  private static <T> T unpack(Struct<T> struct, byte[] bytes) {
    return struct.unpack(ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN));
  }

  private static byte[] hex(String hex) {
    return HexFormat.of().parseHex(hex.replace(" ", ""));
  }

  @Test
  void stateMatchesGoldenBytes() {
    DashState value = new DashState(Drive.HUMAN, AllianceColor.RED);
    assertArrayEquals(hex("03 01"), pack(DashState.struct, value));
    assertEquals(value, unpack(DashState.struct, hex("03 01")));
  }

  @Test
  void clockMatchesGoldenBytes() {
    DashClock value = new DashClock(DashClock.Period.TELEOP, true, 135);
    assertArrayEquals(hex("02 01 87 00"), pack(DashClock.struct, value));
    assertEquals(value, unpack(DashClock.struct, hex("02 01 87 00")));
    assertArrayEquals(hex("00 00 ff ff"), pack(DashClock.struct, DashClock.kNone));
  }

  @Test
  void motionMatchesGoldenBytes() {
    DashMotion value = new DashMotion(1.0f, 2.0f, 0.5f, 0, 0, 0, true);
    byte[] golden = hex("0000803F 00000040 0000003F 000000000000000000000000 01");
    assertEquals(25, DashMotion.struct.getSize());
    assertArrayEquals(golden, pack(DashMotion.struct, value));
    assertEquals(value, unpack(DashMotion.struct, golden));
  }

  @Test
  void pathPointMatchesGoldenBytes() {
    DashPathPoint value = new DashPathPoint(1.0f, 2.0f);
    assertArrayEquals(hex("0000803F 00000040"), pack(DashPathPoint.struct, value));
    assertEquals(value, unpack(DashPathPoint.struct, hex("0000803F 00000040")));
  }

  @Test
  void typeStringsMatchTheContract() {
    assertEquals("struct:DashState", DashState.struct.getTypeString());
    assertEquals("struct:DashClock", DashClock.struct.getTypeString());
    assertEquals("struct:DashMotion", DashMotion.struct.getTypeString());
    assertEquals("struct:DashPathPoint", DashPathPoint.struct.getTypeString());
  }
}
