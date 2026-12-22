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
#ifndef MCP_CAN_H
#define MCP_CAN_H

#include "CANSPI.h"
#include "canhardware.h"

/** \brief CanHardware over the MCP25625 on SPI2 -- ZombieVerter CAN3.
 *
 * Brings CAN3 into the same abstraction as the two native bxCAN cells, so it
 * can be selected by the *Can params and carry ordinary traffic rather than
 * the hardcoded 0x108/0x109 charger path it was limited to.
 *
 * The reason this is more than a thin shim: the MCP25625 has only **three**
 * hardware TX buffers, while the VCU emits in bursts -- one 10 ms scheduler
 * tick can present a dozen or more frames at once. So this class owns a
 * software TX queue which both the device interrupt and the periodic Poll()
 * drain. Without it, a burst silently loses every frame past the third.
 *
 * Ordering is preserved strictly. Frames here carry rolling counters and
 * additive checksums (the Tesla gating table above all), so a frame must never
 * overtake one already queued: a direct push to hardware happens only when the
 * queue is empty.
 *
 * Queue depth, high-water mark and overflow count are exposed deliberately.
 * Test C3-B puts 1342 fps of Tesla party-bus traffic through this path, where
 * bandwidth is not the constraint but burst depth is -- the high-water mark is
 * what turns that test into a margin measurement instead of pass/fail.
 *
 * It also times itself, from the DWT cycle counter. `cpuload` cannot measure
 * this driver: GetCpuLoad() sums each task's *last* execution time, so a sample
 * taken soon after a disturbance reports that disturbance, and it counts task
 * context only -- while most of this driver's work has at times run in the EXTI
 * handler, in a column cpuload cannot see at all. Readings of 4.7 %, 19.7 %,
 * 24.7 % and 49.7 % were all taken on one firmware and one configuration. So
 * the driver reports its own duty cycle over a measured window, counting both
 * contexts, plus the worst-case cost of a single hardware transfer each way.
 *
 * See Phase C3 in docs/TeslaM3RDU_architecture_plan.md.
 */
class McpCan : public CanHardware {
public:
  McpCan();

  /** Re-initialise the device. The bit rate is taken from Param::CAN3Speed by
   *  CANSPI_Initialize(), so the enum argument is accepted for interface
   *  compatibility and does not select the rate. */
  void SetBaudrate(enum baudrates baudrate) override;

  /* CanHardware::Send gained a forceExt argument in libopeninv 6752a71, which
   * is the same commit that removed CanSdo::GetPendingUserspaceSdo() -- still
   * used by stm32_vcu.cpp -- so the two cannot be had at once. This matches the
   * signature of the libopeninv revision this tree pins. When that pin moves,
   * restore "bool forceExt = false" here and forward it in Send(). */
  void Send(uint32_t canId, uint32_t data[2], uint8_t len) override;

  /** Service the device from task context: drain pending RX, then push TX.
   *  Call periodically.
   *
   *  The RX drain is not redundant with the interrupt. The MCP25625's INT pin
   *  is level-active-low, so if the EXTI falling edge is ever missed the pin
   *  stays low, no further edge is produced and interrupt-driven RX stops for
   *  good -- while every statistic still looks healthy. Polling makes that
   *  self-healing, and READ RX BUFFER (0x90/0x94) clears RXnIF on CS rising,
   *  so this path does not depend on the INT line at all. */
  void Poll();

  /** Service the MCP25625 interrupt: drain pending RX, then push TX. Call from
   *  the CAN3 EXTI handler. */
  void HandleInterrupt();

  /* --- Instrumentation (Phase C3) --------------------------------------- */
  uint16_t GetTxQueueDepth() const;
  uint16_t GetTxQueueHighWater() const { return txHighWater; }
  uint32_t GetTxOverflowCount() const { return txOverflow; }
  uint32_t GetRxCount() const { return rxCount; }
  uint32_t GetRxFilteredCount() const { return rxFiltered; }
  /** Times the EXTI handler has run. If this stays put while GetRxCount()
   *  climbs, the INT line is dead and Poll() is carrying RX on its own. */
  uint32_t GetIrqCount() const { return irqCount; }

  /** Share of wall time spent inside this driver since the previous call, as a
   *  percentage, and start a fresh window. Counts task and interrupt context
   *  alike, so unlike `cpuload` it is a true cost for CAN3. Call it on a fixed
   *  cadence: the window is whatever elapsed between calls. */
  float TakeBusyPercent();
  /** Longest single CANSPI_receive() that returned a frame, microseconds. */
  uint16_t GetRxMaxUs() const {
    return (uint16_t)(rxMaxCycles / CYCLES_PER_US);
  }
  /** Longest single CANSPI_Transmit() that loaded a buffer, microseconds. */
  uint16_t GetTxMaxUs() const {
    return (uint16_t)(txMaxCycles / CYCLES_PER_US);
  }
  void ResetStatistics();

  static const uint16_t TXQ_SIZE = 64; /**< frames; must be a power of two */

private:
  /** Times the outermost call into the driver, for the duty figure.
   *
   *  Only the outermost, because the entry points can nest: Poll() runs from
   *  tim4_isr at the highest priority and can preempt the EXTI handler, and a
   *  receive callback may itself call Send(). A preempted span's wall time
   *  already contains the preempting one, so timing both would count it twice.
   */
  class Span {
  public:
    explicit Span(McpCan &owner);
    ~Span();

  private:
    McpCan &owner;
    bool outer;
    uint32_t start;
  };

  /** Core clock is 72 MHz (RCC_CLOCK_HSE8_72MHZ), so cycles to microseconds. */
  static const uint32_t CYCLES_PER_US = 72;

  /** Program the device's masks and filters from the registered user messages.
   *
   *  The registered set is accepted in hardware whenever it fits the six
   *  filters and is all standard, exact-match IDs; otherwise both masks are
   *  opened and everything is taken, as before. Either way the software
   *  Accepts() test still runs, so behaviour is identical to the native path
   *  and hardware filtering is purely a load reduction.
   *
   *  It is a large one on a busy bus. With both buffers open the device must
   *  hand over every frame on the wire, and it has only two of them. */
  void ConfigureFilters() override;

  /** Filters the device has: RXF0/RXF1 feed RXB0, RXF2..RXF5 feed RXB1. */
  static const int HW_FILTERS = 6;

  /** Drain up to `budget` messages. Safe from either context: see the comment
   *  on rxBusy in the implementation. */
  void ServiceRx(uint8_t budget);

  bool Accepts(uint32_t canId) const;
  bool PushHardware(const uCAN_MSG &msg);
  void DrainQueue();

  static const uint16_t TXQ_MASK = TXQ_SIZE - 1;
  /** Messages taken per service call. The device has two RX buffers; the
   *  headroom covers arrivals during the drain, and the bound keeps a
   *  malfunctioning device from spinning here. */
  static const uint8_t RX_BURST = 8;

  uCAN_MSG txQueue[TXQ_SIZE];
  volatile uint16_t txHead;
  volatile uint16_t txTail;
  uint16_t txHighWater;
  uint32_t txOverflow;
  uint32_t rxCount;
  uint32_t rxFiltered;
  uint32_t irqCount;
  volatile bool rxBusy;

  /* Timing. busyCycles accumulates outermost spans and is taken and cleared by
   * TakeBusyPercent(); busyWindowStart is that call's own cycle stamp, so the
   * window is measured rather than assumed from the task period. */
  volatile uint32_t busyCycles;
  uint32_t busyWindowStart;
  volatile uint8_t busyNest;
  volatile uint32_t rxMaxCycles;
  volatile uint32_t txMaxCycles;
};

#endif // MCP_CAN_H
