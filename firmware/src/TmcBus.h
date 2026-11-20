#pragma once
#include "ArmConfig.h"
#include <TMCStepper.h>

// ===========================================================================
//  The TMC2209 UART bus.
//
//  One wire, half duplex, up to four drivers addressed by their MS1/MS2
//  straps. Carries configuration and telemetry only - never motion. Step
//  pulses go down STEP/DIR; this bus decides how the driver interprets them.
// ===========================================================================
// ---------------------------------------------------------------------------
//  One talker at a time.
//
//  Two contexts use this bus: the main loop (config, reports, and the
//  direction of a joint that is about to start) and FastAccelStepper's
//  StepperTask (the direction of a joint reversing mid-move, through the
//  external-pin callback). The task runs at top priority on either core, so
//  without a lock their datagrams interleave byte by byte, a driver throws the
//  garbled write away, and one side's flush eats the other's reply. Every
//  transaction holds this lock. It is recursive, so a locked function can call
//  another. The StepperTask never waits for it (wait = 0): if the bus is busy
//  the callback says "not yet" and FastAccelStepper retries 2 ms later.
// ---------------------------------------------------------------------------
class TmcLock {
public:
  explicit TmcLock(uint32_t waitTicks = 0xFFFFFFFFUL);
  ~TmcLock();
  bool held() const { return ok; }
private:
  bool ok;
  bool took;
};

class TmcBus {
public:
  void begin(Print& log);

  bool probe(uint8_t i);          // re-test the link, updates online[]
  bool ensure(uint8_t i);         // online, or re-probe AND reconfigure
  void applyConfig(uint8_t i);    // push JCFG[i] into the chip
  void applyAll();

  // --- direction ----------------------------------------------------------
  // The DIR pins on this hardware are damaged, so rotation direction is the
  // GCONF.shaft bit and nothing else. Written only when the direction
  // actually inverts, and read back to confirm it landed: a silent
  // direction failure on an open-loop arm means driving the wrong way into
  // a hard stop, and nothing downstream would notice.
  bool setDirection(uint8_t i, bool positive);
  bool directionKnown(uint8_t i) const { return i < STEPPER_COUNT && dirKnown[i]; }
  bool directionPositive(uint8_t i) const { return i < STEPPER_COUNT && dirPos[i]; }
  uint32_t directionWrites() const { return dirWrites; }
  int  readShaftBit(uint8_t i);   // -1 = could not read (CRC error or no reply)

  // Bus health since the last config push, per driver. `lost` comes from the
  // chip's own IFCNT (it counts the writes it accepted), so it catches a
  // garbled write even when nothing on this side noticed.
  struct Health { uint32_t dirWrites, verifyFails, busyRetries; int lost; };
  Health health(uint8_t i);       // reads IFCNT: main loop only
  void noteBusy(uint8_t i) { if (i < STEPPER_COUNT) busy[i]++; }

  // True when the driver has reset since its config was pushed (GSTAT.reset,
  // cleared by applyConfig). A reset - the motor supply dipping, say - puts
  // every register back to power-on values: different microsteps, current and
  // direction, while this side keeps counting as if nothing happened.
  // Unreadable counts as "no news", not as a reset.
  bool driverWasReset(uint8_t i);

  bool online(uint8_t i) const { return i < STEPPER_COUNT && alive[i]; }
  bool allOnline() const;

  void report(Print& out, uint8_t i);       // full decoded status
  void reportBrief(Print& out, uint8_t i);  // one line, for streaming

  TMC2209Stepper* chip(uint8_t i) { return (i < STEPPER_COUNT) ? drv[i] : nullptr; }

  // Raw bus diagnostics, bypassing the library entirely.
  void echoTest(Print& out);
  void addressScan(Print& out);

private:
  bool writeShaft(uint8_t i, bool shaftBit);

  TMC2209Stepper* drv[STEPPER_COUNT] = {nullptr};
  bool alive[STEPPER_COUNT] = {false};
  bool dirPos[STEPPER_COUNT] = {};      // true = counting up
  bool dirKnown[STEPPER_COUNT] = {};    // have we ever written it?
  uint32_t dirWrites = 0;

  // health() bookkeeping: IFCNT when the config was last pushed, and the
  // write datagrams sent since (only shaft writes happen in between).
  void syncCount(uint8_t i);
  int16_t  ifcntBase[STEPPER_COUNT] = {};    // -1 = unknown, set in begin()
  uint32_t sentSince[STEPPER_COUNT] = {};
  uint32_t writesJ[STEPPER_COUNT] = {};
  uint32_t vfails[STEPPER_COUNT] = {};
  volatile uint32_t busy[STEPPER_COUNT] = {};
};

extern TmcBus tmcBus;

// Microstepping straight through CHOPCONF.MRES.
//
// TMCStepper's own microsteps() helpers are not trustworthy here: the setter
// has no case for full step, so microsteps(1) silently does nothing and leaves
// the chip at 256, and the getter has been observed returning 0. That mismatch
// made every commanded move come out 256x too small, which reads as a
// mechanical fault. MRES is one nibble - own it.
void     tmcSetMicrosteps(TMC2209Stepper& t, uint16_t microsteps);
uint8_t  tmcReadMres(TMC2209Stepper& t);          // raw 0..15
uint16_t tmcReadMicrosteps(TMC2209Stepper& t);    // decoded, 0 if invalid
