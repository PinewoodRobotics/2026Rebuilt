package frc.robot.util.dash;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.util.List;

import org.junit.jupiter.api.Test;

import frc.robot.util.dash.DashState.Drive;

class DashCommandHandlerTest {
  private static final long kBoot = 12345;
  private static final List<String> kOptions = List.of("Left", "Right");

  private final DashCommandHandler handler = new DashCommandHandler(kBoot);
  private String selected;

  private long[] send(Drive drive, String... cmd) {
    return handler.handle(cmd, drive, kOptions, name -> selected = name);
  }

  @Test
  void selectsAnOfferedAutoWhileParked() {
    assertArrayEquals(new long[] { 7, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "7", "auto.select", "Left"));
    assertEquals("Left", selected);
  }

  @Test
  void selectsNone() {
    assertArrayEquals(new long[] { 8, DashCommandHandler.kApplied },
        send(Drive.PARKED, "12345", "8", "auto.select", ""));
    assertEquals("", selected);
  }

  @Test
  void rejectsWhileNotParked() {
    for (Drive drive : new Drive[] { Drive.HOLD, Drive.HUMAN, Drive.AUTO, Drive.FAULT, null }) {
      assertArrayEquals(new long[] { 9, DashCommandHandler.kNotAllowed },
          send(drive, "12345", "9", "auto.select", "Left"));
    }
    assertNull(selected);
  }

  @Test
  void rejectsWrongBootId() {
    assertArrayEquals(new long[] { 10, DashCommandHandler.kWrongBootId },
        send(Drive.PARKED, "999", "10", "auto.select", "Left"));
    assertNull(selected);
  }

  @Test
  void rejectsUnknownCommandAndBadArguments() {
    assertArrayEquals(new long[] { 11, DashCommandHandler.kUnknownCommand },
        send(Drive.PARKED, "12345", "11", "intake.speed", "1"));
    assertArrayEquals(new long[] { 12, DashCommandHandler.kBadArguments },
        send(Drive.PARKED, "12345", "12", "auto.select", "Middle"));
    assertArrayEquals(new long[] { 13, DashCommandHandler.kBadArguments },
        send(Drive.PARKED, "12345", "13", "auto.select"));
    assertArrayEquals(new long[] { -1, DashCommandHandler.kBadArguments },
        send(Drive.PARKED, "12345", "x", "auto.select", "Left"));
    assertNull(selected);
  }

  @Test
  void neverAppliesTheSameNonceTwice() {
    send(Drive.PARKED, "12345", "20", "auto.select", "Left");
    send(Drive.PARKED, "12345", "21", "auto.select", "Right");
    assertArrayEquals(new long[] { 20, DashCommandHandler.kNotAllowed },
        send(Drive.PARKED, "12345", "20", "auto.select", "Left"));
    assertEquals("Right", selected);
  }
}
