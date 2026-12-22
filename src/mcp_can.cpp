/*
 * This file is part of the ZombieVerter project.
 *
 * Copyright (C) 2026 Will
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "mcp_can.h"
#include "MCP2515.h"
#include "params.h"
#include <libopencm3/cm3/cortex.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/rtc.h>

namespace {

/** Mask interrupts without clobbering a caller that had already masked them.
 *  DrainQueue() runs from both task and interrupt context, so an unconditional
 *  cm_enable_interrupts() on the way out would re-enable them inside the ISR.
 */
class IrqGuard {
public:
  IrqGuard() : wasMasked(cm_is_masked_interrupts()) {
    if (!wasMasked)
      cm_disable_interrupts();
  }
  ~IrqGuard() {
    if (!wasMasked)
      cm_enable_interrupts();
  }

private:
  bool wasMasked;
};

} // namespace

McpCan::McpCan()
    : txHead(0), txTail(0), txHighWater(0), txOverflow(0), rxCount(0),
      rxFiltered(0), irqCount(0), rxBusy(false), busyCycles(0),
      busyWindowStart(0), busyNest(0), rxMaxCycles(0), txMaxCycles(0) {
  // The cycle counter is this driver's only honest measure of what it costs.
  // It is free once running: a single load from DWT_CYCCNT. If the core turns
  // out not to implement it the calls still compile and simply read zero, so
  // the duty and the maxima report 0 rather than misreporting.
  dwt_enable_cycle_counter();
  busyWindowStart = dwt_read_cycle_counter();

  // Guarded for the same reason as SetBaudrate(), though at construction the
  // scheduler has not started yet and nothing can preempt this.
  IrqGuard guard;
  CANSPI_Initialize();
  CANSPI_ENRx_IRQ();
}

McpCan::Span::Span(McpCan &owner) : owner(owner), outer(false), start(0) {
  // The nesting count is read-modify-write and Poll() can preempt the EXTI
  // handler between the two halves, so it is guarded. Were it not, one lost
  // increment would leave the count stuck non-zero and stop the measurement
  // permanently -- a silent zero, which is worse than a wrong number.
  IrqGuard guard;
  outer = owner.busyNest == 0;
  owner.busyNest++;
  if (outer)
    start = dwt_read_cycle_counter();
}

McpCan::Span::~Span() {
  IrqGuard guard;
  if (outer)
    owner.busyCycles += dwt_read_cycle_counter() - start;
  owner.busyNest--;
}

float McpCan::TakeBusyPercent() {
  uint32_t busy;
  uint32_t now;

  uint32_t window;

  {
    // The window start is taken and replaced under the same mask as the
    // accumulator, so a ResetStatistics() arriving from the SDO server cannot
    // land between the two and produce a window that does not match its count.
    IrqGuard guard;
    now = dwt_read_cycle_counter();
    busy = busyCycles;
    busyCycles = 0;
    // 32 bits of 72 MHz wraps every 59.6 s, so unsigned subtraction gives the
    // right answer for any window shorter than that. The caller's cadence is
    // 100 ms.
    window = now - busyWindowStart;
    busyWindowStart = now;
  }

  if (window == 0)
    return 0.0f;

  return 100.0f * (float)busy / (float)window;
}

void McpCan::SetBaudrate(enum baudrates) {
  // CANSPI_Initialize() selects CNF1..3 from Param::CAN3Speed, so the rate is
  // changed by writing that param and calling this, not by the argument.
  //
  // The mask is load-bearing. This runs from Param::Change, which for an SDO
  // write executes in the CAN RX interrupt -- priority 0xe<<4, near the bottom.
  // Poll() drives SPI to this same device from tim4_isr at priority 0, the top,
  // so without the mask it preempts the re-initialisation part-way through a
  // transaction, drives CS a second time and leaves both ends of the bus
  // desynced. The CAN RX interrupt then never returns from the SPI wait, which
  // kills the SDO server while the scheduler carries on at a higher priority:
  // the board looks alive and transmits normally, but answers nothing.
  IrqGuard guard;
  CANSPI_Initialize();
  CANSPI_ENRx_IRQ();
}

bool McpCan::PushHardware(const uCAN_MSG &msg) {
  // CANSPI_Transmit takes a non-const pointer and returns 0 when all three
  // hardware buffers are busy -- which is exactly the queue's trigger.
  uCAN_MSG tmp = msg;

  // Both callers hold an IrqGuard across this, so the span cannot be preempted
  // and the maximum is a real transfer time rather than an interrupted one.
  // Timed only when a buffer was actually loaded: a refused call returns after
  // reading TXBnCTRL alone and is a different, much shorter transaction.
  const uint32_t t0 = dwt_read_cycle_counter();
  const bool sent = CANSPI_Transmit(&tmp) != 0;
  const uint32_t elapsed = dwt_read_cycle_counter() - t0;

  if (sent && elapsed > txMaxCycles)
    txMaxCycles = elapsed;

  return sent;
}

void McpCan::Send(uint32_t canId, uint32_t data[2], uint8_t len) {
  // Timed as an entry point in its own right. Most of this driver's transmit
  // cost is here, not in DrainQueue(): the queue is bypassed whenever it is
  // empty, so on an uncongested bus every frame is pushed to hardware straight
  // from this call.
  Span span(*this);

  uCAN_MSG msg;

  msg.frame.idType =
      (canId > 0x7FF) ? dEXTENDED_CAN_MSG_ID_2_0B : dSTANDARD_CAN_MSG_ID_2_0B;
  msg.frame.id = canId;
  msg.frame.dlc = len > 8 ? 8 : len;

  const uint8_t *src = (const uint8_t *)data;
  msg.frame.data0 = src[0];
  msg.frame.data1 = src[1];
  msg.frame.data2 = src[2];
  msg.frame.data3 = src[3];
  msg.frame.data4 = src[4];
  msg.frame.data5 = src[5];
  msg.frame.data6 = src[6];
  msg.frame.data7 = src[7];

  IrqGuard guard;

  // Strict ordering: only bypass the queue when nothing is already waiting,
  // otherwise a frame could overtake one queued earlier and break a rolling
  // counter or an additive checksum sequence.
  if (txHead == txTail && PushHardware(msg))
    return;

  const uint16_t next = (uint16_t)((txHead + 1) & TXQ_MASK);

  if (next == txTail) {
    // Queue full. Drop and count: a dropped frame is recoverable, a stalled
    // scheduler is not.
    txOverflow++;
    return;
  }

  txQueue[txHead] = msg;
  txHead = next;

  const uint16_t depth = (uint16_t)((txHead - txTail) & TXQ_MASK);
  if (depth > txHighWater)
    txHighWater = depth;
}

void McpCan::DrainQueue() {
  IrqGuard guard;

  while (txHead != txTail) {
    if (!PushHardware(txQueue[txTail]))
      break; // no free hardware buffer; the next interrupt or Poll() retries
    txTail = (uint16_t)((txTail + 1) & TXQ_MASK);
  }
}

void McpCan::Poll() {
  Span span(*this);
  ServiceRx(RX_BURST);
  DrainQueue();
}

void McpCan::HandleInterrupt() {
  Span span(*this);
  irqCount++;
  ServiceRx(RX_BURST);
  DrainQueue();
}

/** Both callers reach this, and they can nest in one direction.
 *
 *  Ms1Task runs from tim4_isr at NVIC priority 0, the highest on the board,
 *  so Poll() can preempt the EXTI handler part-way through a drain -- the
 *  reverse never happens. Two things would break if that were ignored: an SPI
 *  transaction to the MCP25625 could interleave with another, and HandleRx
 *  could be re-entered, which it never was while RX came only from the ISR.
 *
 *  rxBusy closes both. Whichever context gets in first finishes its drain; the
 *  other sees the flag and returns, losing nothing, because the first is still
 *  draining and Poll() comes round again in a millisecond. Each SPI
 *  transaction additionally runs under IrqGuard so it completes whole.
 */
void McpCan::ServiceRx(uint8_t budget) {
  {
    IrqGuard guard;
    if (rxBusy)
      return;
    rxBusy = true;
  }

  uCAN_MSG msg;

  for (uint8_t handled = 0; handled < budget; handled++) {
    bool received;

    {
      // Masked throughout, so this span is a clean transfer time. Timed only
      // when a frame came back: a read that finds both buffers empty stops
      // after the status byte and would understate the per-frame cost.
      IrqGuard guard;
      const uint32_t t0 = dwt_read_cycle_counter();
      received = CANSPI_receive(&msg) != 0;
      const uint32_t elapsed = dwt_read_cycle_counter() - t0;
      if (received) {
        rxCount++;
        if (elapsed > rxMaxCycles)
          rxMaxCycles = elapsed;
      }
    }

    if (!received)
      break;

    if (!Accepts(msg.frame.id)) {
      rxFiltered++;
      continue;
    }

    uint32_t data[2];
    uint8_t *dst = (uint8_t *)data;
    dst[0] = msg.frame.data0;
    dst[1] = msg.frame.data1;
    dst[2] = msg.frame.data2;
    dst[3] = msg.frame.data3;
    dst[4] = msg.frame.data4;
    dst[5] = msg.frame.data5;
    dst[6] = msg.frame.data6;
    dst[7] = msg.frame.data7;

    lastRxTimestamp = rtc_get_counter_val();
    HandleRx(msg.frame.id, data, msg.frame.dlc);
  }

  rxBusy = false;
}

namespace {

/** Standard-ID encoding for a filter or mask register quad. */
void EncodeStdId(uint32_t id, uint8_t out[4]) {
  out[0] = (uint8_t)(id >> 3);          /* SIDH */
  out[1] = (uint8_t)((id & 0x07) << 5); /* SIDL, EXIDE clear: standard only */
  out[2] = 0;                           /* EID8 */
  out[3] = 0;                           /* EID0 */
}

} // namespace

void McpCan::ConfigureFilters() {
  static const uint8_t filterAddr[HW_FILTERS] = {
      MCP2515_RXF0SIDH, MCP2515_RXF1SIDH, MCP2515_RXF2SIDH,
      MCP2515_RXF3SIDH, MCP2515_RXF4SIDH, MCP2515_RXF5SIDH};

  /* The device can do the filtering only for a small set of plain standard
   * IDs. Anything else -- a masked registration, an extended ID, more ids than
   * filters, or none at all -- falls back to taking everything. */
  bool useHardware =
      nextUserMessageIndex > 0 && nextUserMessageIndex <= HW_FILTERS;

  for (int i = 0; i < nextUserMessageIndex && useHardware; i++) {
    if (userMasks[i] != 0 || userIds[i] > 0x7FF)
      useHardware = false;
  }

  /* Masks and filters are writable only in configuration mode, and Poll()
   * drives SPI to this device from tim4_isr at the highest priority, so it
   * must be kept out for the whole sequence. */
  IrqGuard guard;

  MCP2515_SetTo_ConfigMode();

  /* Enable rollover. CANSPI_Initialize() never writes RXB0CTRL, so BUKT sits
   * at its reset default of 0 and a frame arriving while RXB0 is full is
   * simply dropped -- RXB1 is unreachable, because its mask is all ones
   * against filters of zero and so matches only id 0x000. The device has been
   * running on one buffer of the two. */
  MCP2515_Bit_Modify(MCP2515_RXB0CTRL, 0x04, 0x04);

  uint8_t quad[4];

  if (useHardware) {
    /* Exact match on all eleven id bits, for both buffers. */
    const uint8_t exact[4] = {0xFF, 0xE0, 0x00, 0x00};

    MCP2515_Write_ByteSequence(MCP2515_RXM0SIDH, MCP2515_RXM0EID0,
                               (uint8_t *)exact);
    MCP2515_Write_ByteSequence(MCP2515_RXM1SIDH, MCP2515_RXM1EID0,
                               (uint8_t *)exact);

    /* Spread the ids over all six filters, repeating to fill. Every id then
     * sits in at least one filter, and an unused slot duplicates a wanted id
     * rather than being left matching 0x000. */
    for (int i = 0; i < HW_FILTERS; i++) {
      EncodeStdId(userIds[i % nextUserMessageIndex], quad);
      MCP2515_Write_ByteSequence(filterAddr[i], filterAddr[i] + 3, quad);
    }
  } else {
    /* Take everything: a zero mask compares no bits, so the filters are moot.
     * RXM1 is opened too, which CANSPI_Initialize() does not do -- it leaves
     * it at all ones, which is what made RXB1 dead. */
    const uint8_t open[4] = {0x00, 0x00, 0x00, 0x00};

    MCP2515_Write_ByteSequence(MCP2515_RXM0SIDH, MCP2515_RXM0EID0,
                               (uint8_t *)open);
    MCP2515_Write_ByteSequence(MCP2515_RXM1SIDH, MCP2515_RXM1EID0,
                               (uint8_t *)open);
  }

  MCP2515_SetTo_NormalMode();
}

bool McpCan::Accepts(uint32_t canId) const {
  // Same semantics as the native filter banks: mask 0 means an exact match.
  for (int i = 0; i < nextUserMessageIndex; i++) {
    if (userMasks[i] == 0) {
      if (canId == userIds[i])
        return true;
    } else if ((canId & userMasks[i]) == (userIds[i] & userMasks[i])) {
      return true;
    }
  }
  return false;
}

uint16_t McpCan::GetTxQueueDepth() const {
  IrqGuard guard;
  return (uint16_t)((txHead - txTail) & TXQ_MASK);
}

void McpCan::ResetStatistics() {
  IrqGuard guard;
  txHighWater = 0;
  txOverflow = 0;
  rxCount = 0;
  rxFiltered = 0;
  irqCount = 0;
  rxMaxCycles = 0;
  txMaxCycles = 0;
  busyCycles = 0;
  busyWindowStart = dwt_read_cycle_counter();
  // Lives in CANSPI.cpp, not this class, but it is a CAN3 transmit statistic
  // and reads "since this configuration" like every other one here.
  canspiTxBadId = 0;
  canspiTxRts = 0;
}
