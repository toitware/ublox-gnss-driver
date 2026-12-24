// Copyright (C) 2021 Toitware ApS. All rights reserved.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

// Driver for Max M8 GPS module.

import .diagnostics
import gnss-location show GnssLocation
import io
import location show Location
import log
import math
import monitor
import reader as old-reader
import serial
import ubx-message

import .reader
import .writer

I2C-ADDRESS ::= 0x42

class Driver:
  static METER-TO-MILLIMETER ::= 1000
  static METER-TO-CENTIMETER ::= 100
  static COORDINATE-FACTOR /float ::= 10_000_000.0

  static QUALITY-SAT-COUNT_ ::= 4

  static RETRY-DELAY_ ::= Duration --s=1

  time-to-first-fix_ /Duration := Duration.ZERO
  waiters_ := []

  diagnostics_ /Diagnostics := Diagnostics --known-satellites=0 --satellites-in-view=0 --signal-quality=0.0 --time-to-first-fix=Duration.ZERO
  location_ /GnssLocation? := null
  adapter_ /Adapter_
  logger_ /log.Logger
  starter_ /Task? := null
  runner_ /Task? := null

  /**
  Creates a new driver object.

  The $reader should be an $io.Reader, but $old-reader.Reader objects are
    still supported for backwards compatibility. Support for $old-reader.Reader
    is deprecated and will be removed in a future release.
  Use $Reader to create an $io.Reader from a $serial.Device.

  The $writer should be an $io.Writer, but "old-style" writers are still
    supported for backwards compatibility. Support for "old-style" writers is
    deprecated and will be removed in a future release.
  Use $Writer to create an $io.Writer from a $serial.Device.
  */
  constructor reader writer logger=log.default --auto-run/bool=true:
    if reader is old-reader.Reader:
      reader = io.Reader.adapt reader

    if writer is not io.Writer:
      writer = io.Writer.adapt writer

    logger_ = logger
    adapter_ = Adapter_ reader writer logger

    if auto-run: starter_ = task --background:: run-when-available_

  time-to-first-fix -> Duration: return time-to-first-fix_

  diagnostics -> Diagnostics: return diagnostics_

  location -> GnssLocation?:
    return location_

  location --blocking -> GnssLocation:
    latch := monitor.Latch
    waiters_.add latch
    return latch.get

  /**
  Calls $run until it succeeds.

  Nobody could catch an error in the task that uses this function. The receiver might
    not answer yet if it was turned on at the same time.
  */
  run-when-available_ -> none:
    while true:
      error := catch --unwind=(: it == io.Reader.UNEXPECTED-END-OF-READER):
        run
        return
      logger_.warn "failed to start the receiver" --tags={"error": error}
      sleep RETRY-DELAY_

  run:
    assert: not runner_
    adapter_.flush
    start-periodic-nav-packets_
    runner_ = task::
      while true:
        message := next-message_
        if message is ubx-message.NavStatus:
          process-nav-status_ message as ubx-message.NavStatus
        else if message is ubx-message.NavPvt:
          process-nav-pvt_ message as ubx-message.NavPvt
        else if message is ubx-message.NavSat:
          process-nav-sat_ message as ubx-message.NavSat

  /**
  Returns the next message of the receiver.

  Reading can fail, for example because of a disturbance on the I2C bus. Nobody
    could catch such an error, as this function runs in its own task. The function
    thus tries again until the receiver answers.
  */
  next-message_ -> ubx-message.Message:
    is-configured := true
    while true:
      error := catch --unwind=(: it == io.Reader.UNEXPECTED-END-OF-READER):
        // The receiver forgets its configuration if it loses power.
        if not is-configured: start-periodic-nav-packets_
        is-configured = true
        return adapter_.next-message
      logger_.warn "failed to read from the receiver" --tags={"error": error}
      is-configured = false
      sleep RETRY-DELAY_

  reset:
    adapter_.reset

  close:
    if starter_:
      starter_.cancel
      starter_ = null
    if runner_:
      runner_.cancel
      runner_ = null

  process-nav-status_ message/ubx-message.NavStatus:
    if time-to-first-fix_.in-ns != 0: return

    time-to-first-fix_ = Duration --ms=message.time-to-first-fix

  process-nav-pvt_ message/ubx-message.NavPvt:
    if message.is-gnss-fix:
      location_ = GnssLocation
        Location message.lat / COORDINATE-FACTOR message.lon / COORDINATE-FACTOR
        message.height-msl.to-float / METER-TO-MILLIMETER
        message.utc-time
        message.horizontal-acc.to-float / METER-TO-MILLIMETER
        message.vertical-acc.to-float / METER-TO-MILLIMETER
      waiters := waiters_
      waiters_ = []
      waiters.do: it.set location_

  process-nav-sat_ message/ubx-message.NavSat:
    cnos ::= []
    satellite-count ::= message.num-svs
    satellite-count.repeat: | index |
      satellite-data ::= message.satellite-data index
      cnos.add satellite-data.cno

    cnos.sort --in-place: | a b | b - a
    n ::= min cnos.size QUALITY-SAT-COUNT_
    sum := 0.0
    n.repeat: sum += cnos[it]
    quality ::= sum / QUALITY-SAT-COUNT_

    satellites-in-view := cnos.reduce --initial=0: | count cno |
      count + (cno > 0 ? 1 : 0)
    known-satellites := satellite-count
    diagnostics_ = Diagnostics
        --time-to-first-fix=time-to-first-fix
        --signal-quality=quality
        --satellites-in-view=satellites-in-view
        --known-satellites=known-satellites

  start-periodic-nav-packets_:
    set-message-rate_ ubx-message.Message.NAV ubx-message.NavStatus.ID 1
    set-message-rate_ ubx-message.Message.NAV ubx-message.NavPvt.ID 1
    set-message-rate_ ubx-message.Message.NAV ubx-message.NavSat.ID 1

  set-message-rate_ class-id message-id rate:
    adapter_.send-packet (ubx-message.CfgMsg.message-rate --msg-class=class-id --msg-id=message-id --rate=rate).to-byte-array

class Adapter_:
  static STREAM-DELAY_ ::= Duration --ms=1

  logger_/log.Logger
  reader_/io.Reader
  writer_/io.Writer

  constructor .reader_ .writer_ .logger_:

  flush:
    // Flush all data up to this point.
    wait-until-receiver-available_

  reset:
    wait-until-receiver-available_
    // Reset and reload configuration (cold boot + reboot of processes).
    send-packet (ubx-message.CfgRst --reset-mode=1).to-byte-array
    // Wait for the reload to take effect, before flushing stale data.
    // This was tested with 10ms, so using 50ms.
    sleep --ms=50
    flush

  send-packet bytes/ByteArray:
    writer_.write bytes
    sleep STREAM-DELAY_

  send-ubx message/ubx-message.Message:
    writer_.write message.to-byte-array
    sleep STREAM-DELAY_

  next-message -> ubx-message.Message:
    while true:
      peek ::= reader_.peek-byte 0
      if peek == 0xb5: // UBX protocol
        start ::= Time.now
        e := catch: return ubx-message.Message.from-reader reader_
        log.warn "error parsing ubx message" --tags={"error": e}
      // Go to next byte.
      reader_.skip 1

  wait-until-receiver-available_:
    // Block until we can read from the device.
    first ::= reader_.read

    // Consume all data from the device before continuing (without blocking).
    while true:
      e := catch:
        with-timeout --ms=0:
          reader_.read
      if e: return
