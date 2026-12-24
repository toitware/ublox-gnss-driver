// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import expect show *
import io
import monitor
import ublox-gnss

/** Tests that calls of 'location --blocking' that time out don't leak memory. */
main:
  channel := monitor.Channel 10
  driver := ublox-gnss.Driver (TestReader channel) io.Buffer
  // The driver waits for the first data of the receiver.
  channel.send #[0]

  // There is no fix yet.
  100.repeat:
    expect-throw DEADLINE-EXCEEDED-ERROR:
      with-timeout --ms=1: driver.location --blocking
  expect-equals 0 driver.waiters_.size

  // Waiting for a fix still works.
  location := null
  done := monitor.Latch
  task::
    location = driver.location --blocking
    done.set true
  sleep --ms=10
  channel.send create-fix
  with-timeout --ms=5_000: done.get
  expect-equals 55.0 location.latitude
  expect-equals 0 driver.waiters_.size
  driver.close

class TestReader extends io.Reader:
  channel_/monitor.Channel

  constructor .channel_:

  read_ -> ByteArray?:
    return channel_.receive

/** Creates a UBX-NAV-PVT message with a 3D fix. */
create-fix -> ByteArray:
  message := ByteArray 8 + 92
  message.replace 0 #[0xb5, 0x62, 0x01, 0x07, 92, 0]
  payload := message[6 .. 6 + 92]
  io.LITTLE-ENDIAN.put-uint16 payload 4 2026  // Year.
  payload[6] = 1   // Month.
  payload[7] = 1   // Day.
  payload[11] = 7  // The date and the time are valid.
  payload[20] = 3  // 3D fix.
  payload[21] = 1  // The fix is OK.
  io.LITTLE-ENDIAN.put-int32 payload 28 550_000_000  // Latitude.
  a := 0
  b := 0
  for i := 2; i < message.size - 2; i++:
    a = (a + message[i]) & 0xff
    b = (b + a) & 0xff
  message[message.size - 2] = a
  message[message.size - 1] = b
  return message
