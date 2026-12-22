/*
    (c) 2016 Microchip Technology Inc. and its subsidiaries. You may use this
    software and any derivatives exclusively with Microchip products.

    THIS SOFTWARE IS SUPPLIED BY MICROCHIP "AS IS". NO WARRANTIES, WHETHER
    EXPRESS, IMPLIED OR STATUTORY, APPLY TO THIS SOFTWARE, INCLUDING ANY IMPLIED
    WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY, AND FITNESS FOR A
    PARTICULAR PURPOSE, OR ITS INTERACTION WITH MICROCHIP PRODUCTS, COMBINATION
    WITH ANY OTHER PRODUCTS, OR USE IN ANY APPLICATION.

    IN NO EVENT WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE,
    INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND
    WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP HAS
    BEEN ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE FORESEEABLE. TO THE
    FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL CLAIMS IN
    ANY WAY RELATED TO THIS SOFTWARE WILL NOT EXCEED THE AMOUNT OF FEES, IF ANY,
    THAT YOU HAVE PAID DIRECTLY TO MICROCHIP FOR THIS SOFTWARE.

    MICROCHIP PROVIDES THIS SOFTWARE CONDITIONALLY UPON YOUR ACCEPTANCE OF THESE
    TERMS.
*/

// #include "can_spi.h"    /* Modified manually, Mysil */
#include "CANSPI.h"
#include "MCP2515.h"
#include "params.h"

/**
    Local Function Prototypes
*/
uint32_t convertReg2ExtendedCANid(uint8_t tempRXBn_EIDH, uint8_t tempRXBn_EIDL,
                                  uint8_t tempRXBn_SIDH, uint8_t tempRXBn_SIDL);
uint32_t convertReg2StandardCANid(uint8_t tempRXBn_SIDH, uint8_t tempRXBn_SIDL);
void convertCANid2Reg(uint32_t tempPassedInID, uint8_t canIdType,
                      id_reg_t *passedIdReg);

/**
    Local Variables
*/
ctrl_status_t ctrlStatus;
ctrl_error_status_t errorStatus;

/* Frames whose id did not reach the transmit buffer on the first load; see
 * CANSPI_Transmit(). Published as Can3TxBadId. */
volatile uint32_t canspiTxBadId = 0;

/* Every RequestToSend this driver issues on CAN3. The release-path test: each
 * RTS releases exactly one buffer, so if this matches the frames ZV is
 * commanded to send while MORE than that appear on the wire, the extra frames
 * were never released by this driver and nothing here is sending twice.
 * Published as Can3TxRts. */
volatile uint32_t canspiTxRts = 0;
/* idReg used to live here, at file scope, shared by every caller of
 * CANSPI_Transmit(). McpCan reaches that function only under an IrqGuard, but
 * amperaheater.cpp and chademo.cpp call it directly with no mask at all, so one
 * frame's id could be loaded with another frame's data. It is now a local. */

/**
 CAN SPI APIs
*/

void CANSPI_ENRx_IRQ(void) {
  MCP2515_Bit_Modify(MCP2515_CANINTF, 0x43, 0x00); // clear irqs
  MCP2515_Bit_Modify(MCP2515_CANINTE, 0x43,
                     0x43); // Enable Receive and wake interrupts
}
// test
void CANSPI_CLR_IRQ(void) {
  MCP2515_Bit_Modify(MCP2515_CANINTF, 0x43, 0x00); // clear irqs
}

void CANSPI_Sleep(void) {
  MCP2515_Bit_Modify(MCP2515_CANINTF, 0x40,
                     0x00); // clear CAN bus wakeup interrupt
  MCP2515_Bit_Modify(MCP2515_CANINTE, 0x40,
                     0x40); // enable CAN bus activity wakeup
  MCP2515_SetTo_Sleep_Mode();
}

void CANSPI_Initialize(void) {
  RXF0 RXF0reg;
  RXF1 RXF1reg;
  RXF2 RXF2reg;
  RXF3 RXF3reg;
  RXF4 RXF4reg;
  RXF5 RXF5reg;
  RXM0 RXM0reg;
  RXM1 RXM1reg;

  /**
  Mask and Filter definitions
  .............................................................
  CAN ID		Mask				Filter		Buffer
  .............................................................
  0x444		Acceptance Mask 0		Filter 0	RXB0
  0x555		Acceptance Mask 0		Filter 0	RXB0
  0x666		Acceptance Mask 1		Filter 1	RXB1
  .............................................................
  */

  // Initialize Rx Mask values
  RXM0reg.RXM0SIDH = 0x00;
  RXM0reg.RXM0SIDL = 0x00;
  RXM0reg.RXM0EID8 = 0x00;
  RXM0reg.RXM0EID0 = 0x00;

  RXM1reg.RXM1SIDH = 0xFF;
  RXM1reg.RXM1SIDL = 0xFF;
  RXM1reg.RXM1EID8 = 0xFF;
  RXM1reg.RXM1EID0 = 0xFF;

  // Initialize Rx Filter values
  RXF0reg.RXF0SIDH = 0x88;
  RXF0reg.RXF0SIDL = 0x80;
  RXF0reg.RXF0EID8 = 0x00;
  RXF0reg.RXF0EID0 = 0x00;

  RXF1reg.RXF1SIDH = 0xCC;
  RXF1reg.RXF1SIDL = 0xC0;
  RXF1reg.RXF1EID8 = 0x00;
  RXF1reg.RXF1EID0 = 0x00;

  RXF2reg.RXF2SIDH = 0x00;
  RXF2reg.RXF2SIDL = 0x00;
  RXF2reg.RXF2EID8 = 0x00;
  RXF2reg.RXF2EID0 = 0x00;

  RXF3reg.RXF3SIDH = 0x00;
  RXF3reg.RXF3SIDL = 0x00;
  RXF3reg.RXF3EID8 = 0x00;
  RXF3reg.RXF3EID0 = 0x00;

  RXF4reg.RXF4SIDH = 0x00;
  RXF4reg.RXF4SIDL = 0x00;
  RXF4reg.RXF4EID8 = 0x00;
  RXF4reg.RXF4EID0 = 0x00;

  RXF5reg.RXF5SIDH = 0x00;
  RXF5reg.RXF5SIDL = 0x00;
  RXF5reg.RXF5EID8 = 0x00;
  RXF5reg.RXF5EID0 = 0x00;

  MCP2515_Initialize();

  /* Reset the device before configuring it.
   *
   * Without this there is no way back from a wedged MCP. CNF1..3 are writable
   * only in configuration mode, and MCP2515_SetTo_ConfigMode() asks politely:
   * it writes CANCTRL and re-reads CANSTAT, but a transmission already in
   * flight has to finish first. Put the device on a bus whose bitrate it does
   * not share -- which is what happens when the parameter flash is lost and
   * CAN3Speed falls back to its 33.3k default on a 500k bus -- and that
   * transmission never finishes. TXREQ stays set on all three buffers, the
   * mode request times out, the CNF writes are discarded, and the rate cannot
   * be corrected at runtime. A power cycle does not help either, because the
   * next boot reads the same flash and lands in the same state. Seen on the
   * bench 2026-12-22, and it cost a recovery.
   *
   * The RESET instruction is unconditional: it aborts any pending
   * transmission and leaves the device in configuration mode, so everything
   * below can proceed. SetBaudrate() re-runs this function, which is what
   * makes a runtime rate change work at all.
   *
   * The datasheet asks for the oscillator to be stable before the next SPI
   * access -- 128 OSC cycles, 8 us at 16 MHz. The loop is far longer than
   * that: this runs at boot and on a rate change, never per frame, so the
   * cost does not matter and the margin is worth having.
   */
  MCP2515_Reset();
  for (volatile uint32_t i = 0; i < 50000; i++) {
    /* ~2 ms at 72 MHz */
  }

  MCP2515_SetTo_ConfigMode();

  // Write Filter and Mask values to CAN controller
  MCP2515_Write_ByteSequence(MCP2515_RXM0SIDH, MCP2515_RXM0EID0,
                             &(RXM0reg.RXM0SIDH));
  MCP2515_Write_ByteSequence(MCP2515_RXM1SIDH, MCP2515_RXM1EID0,
                             &(RXM1reg.RXM1SIDH));
  MCP2515_Write_ByteSequence(MCP2515_RXF0SIDH, MCP2515_RXF0EID0,
                             &(RXF0reg.RXF0SIDH));
  MCP2515_Write_ByteSequence(MCP2515_RXF1SIDH, MCP2515_RXF1EID0,
                             &(RXF1reg.RXF1SIDH));
  MCP2515_Write_ByteSequence(MCP2515_RXF2SIDH, MCP2515_RXF2EID0,
                             &(RXF2reg.RXF2SIDH));
  MCP2515_Write_ByteSequence(MCP2515_RXF3SIDH, MCP2515_RXF3EID0,
                             &(RXF3reg.RXF3SIDH));
  MCP2515_Write_ByteSequence(MCP2515_RXF4SIDH, MCP2515_RXF4EID0,
                             &(RXF4reg.RXF4SIDH));
  MCP2515_Write_ByteSequence(MCP2515_RXF5SIDH, MCP2515_RXF5EID0,
                             &(RXF5reg.RXF5SIDH));

  // Initialize CAN Timings
  if (Param::GetInt(Param::CAN3Speed) == 1) {
    MCP2515_Write_Byte(MCP2515_CNF1, 0x40); // 500kbps at 16HMz xtal.
    MCP2515_Write_Byte(MCP2515_CNF2, 0xe5);
    MCP2515_Write_Byte(MCP2515_CNF3, 0x83);
  }

  if (Param::GetInt(Param::CAN3Speed) == 2) {
    MCP2515_Write_Byte(MCP2515_CNF1, 0x03); // 100kbps at 16HMz xtal.
    MCP2515_Write_Byte(MCP2515_CNF2, 0xFA);
    MCP2515_Write_Byte(MCP2515_CNF3, 0x87);
  }

  if (Param::GetInt(Param::CAN3Speed) == 0) {
    MCP2515_Write_Byte(MCP2515_CNF1, 0x4E); // 33kbps at 16HMz xtal.
    MCP2515_Write_Byte(MCP2515_CNF2, 0xe5);
    MCP2515_Write_Byte(MCP2515_CNF3, 0x83);
  }

  /* Transmit priority, descending by buffer number, so that the rotation in
   * CANSPI_Transmit() never raises priority above a frame already queued.
   *
   * TXP<1:0> are the low two bits of TXBnCTRL and reset to 00 on all three
   * buffers. Left there, the buffers tie, and the tie goes to the HIGHEST
   * buffer number. MCP25625 Silicon Errata DS80000774A says so while
   * describing its own workaround: "Since all buffers are configured with the
   * same priority, TXB2 will be transmitted first, followed by TXB1 and TXB0."
   *
   * That errata, Issue 1 "Module: CAN Module", is the defect we hit. A
   * transmit buffer becomes corrupted when:
   *   1. a lower priority buffer (per TXBnCTRL.TXP) is "pending" transmission,
   *      not actually transmitting;
   *   2. a higher priority buffer becomes "pending" during the trigger pulse,
   *      1 t_OSC wide, that starts the lower priority buffer transmitting;
   *   3. the buffers attempt to re-prioritise, fail, and corruption occurs.
   *
   * The rotation loads 0 then 1 then 2, so with equal priorities every release
   * but the first outranks what is still pending -- condition 2 exactly. A
   * frame then goes out carrying one buffer's arbitration id with another's
   * DLC and data. Measured at about one frame in 60,000 on the party bus,
   * which the C3-B pass criteria cannot see.
   *
   * Reference note: DS80000774A is the device errata and is the citation to
   * use. The MCP25625 data sheet is DS20005282B. DS21801E, cited here
   * previously, is the data sheet for the MCP2515 Revision B4 die inside this
   * dual-die part -- correct about the tie-break but not the device document.
   *
   * Writing TXP descending makes the device's order agree with the software
   * rotation, so loading 0, 1, 2 walks priority DOWN and the trigger condition
   * never arises within a cycle.
   *
   * It does NOT cover the wrap from TXB2 back to TXB0, which raises priority
   * again if either later buffer is still pending -- a reduction from two
   * transmits in three to one in three, not a cure. The wrap is the case with
   * the most settling time behind it, three frame-times, so the residual
   * should be well under a third of the old rate. 300 s of soak, 677,695
   * frames, found 0 anomalies against 7 for the tied-priority baseline, so the
   * residual is at least small -- but absence over 677k frames is not proof
   * that the wrap cannot bite.
   *
   * None of the errata's own workarounds is quite what we do here, so for the
   * record they are:
   *   - Load and RTS in descending priority order, then WAIT for the last
   *     buffer to transmit before refilling the first. That is this scheme
   *     plus a full-drain barrier, and the barrier is what we leave out.
   *   - "RTS of all full buffers at the same time. The internal buffer
   *     priority will determine the transmission sequence." One RTS with all
   *     three bits set has no staggered pending transition to catch, so it
   *     closes the wrap outright. It needs the driver to batch, which this one
   *     does not.
   *   - "Send messages one at a time (i.e., check TXnIF before sending the
   *     next message)." Removing the wrap this way means one buffer released
   *     on the TXnIF interrupt, which needs CANINTE.TXnIE enabled; C3o showed
   *     that one buffer polled, as here, loses 10 % of frames.
   *
   * Config mode does not clear these, and ConfigureFilters() never writes
   * TXBnCTRL, so they survive a filter change. SetBaudrate() re-runs this
   * function and rewrites them. TXREQ is bit 3 and is written 0 here, which is
   * correct: nothing is queued during initialisation.
   */
  MCP2515_Write_Byte(MCP2515_TXB0CTRL, 0x03); /* TXP = 11, highest */
  MCP2515_Write_Byte(MCP2515_TXB1CTRL, 0x02); /* TXP = 10 */
  MCP2515_Write_Byte(MCP2515_TXB2CTRL, 0x01); /* TXP = 01, lowest */

  MCP2515_SetTo_NormalMode();
}

/* TXREQ, bit 3 of TXBnCTRL. Read the register directly rather than taking the
 * bit from READ STATUS: see the note on the rotation below. */
#define MCP2515_TXREQ 0x08

/** Hand a frame to the first free transmit buffer, in rotation.
 *
 *  The buffer is chosen by a software counter and never by reading back the
 *  state of the buffer just used. Picking by READ STATUS loses frames: two
 *  frames sent back to back are microseconds apart, and the status read for the
 *  second can land before TXREQ from the first has propagated. The buffer then
 *  reads free when it is not. Loading it is ignored by the device, because it
 *  ignores writes to a buffer whose TXREQ is set, RequestToSend re-triggers the
 *  frame already sitting there, and the new frame is lost while this function
 *  still reports success.
 *
 *  Measured on the bench before this change: of 0x300 and 0x100 sent from one
 *  call, 0x300 went out twice 0.15-0.18 ms apart and 0x100 never appeared, for
 *  roughly 0.04 % of frames.
 *
 *  Advancing first means consecutive calls always address different buffers, so
 *  the flag just written is never the one examined. The TXREQ check that
 *  remains is a genuine busy test on a buffer last used three frames ago, with
 *  ample time to have settled, and it keeps a congested bus from overwriting a
 *  frame still waiting to go. Returning 0 when all three are busy is what tells
 *  the caller to queue.
 */
uint8_t CANSPI_Transmit(uCAN_MSG *tempCanMsg) {
  static const uint8_t loadInst[3] = {
      MCP2515_LOAD_TXB0SIDH, MCP2515_LOAD_TXB1SIDH, MCP2515_LOAD_TXB2SIDH};
  static const uint8_t rtsInst[3] = {MCP2515_RTS_TX0, MCP2515_RTS_TX1,
                                     MCP2515_RTS_TX2};
  static const uint8_t ctrlReg[3] = {MCP2515_TXB0CTRL, MCP2515_TXB1CTRL,
                                     MCP2515_TXB2CTRL};
  static uint8_t nextBuffer = 0;

  id_reg_t idReg;

  idReg.tempSIDH = 0;
  idReg.tempSIDL = 0;
  idReg.tempEID8 = 0;
  idReg.tempEID0 = 0;

  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    const uint8_t buffer = nextBuffer;

    nextBuffer++;
    if (nextBuffer > 2)
      nextBuffer = 0;

    if ((MCP2515_Read_Byte(ctrlReg[buffer]) & MCP2515_TXREQ) != 0)
      continue; /* still sending an earlier frame */

    convertCANid2Reg(tempCanMsg->frame.id, tempCanMsg->frame.idType, &idReg);

    MCP2515_Load_TxSequence(loadInst[buffer], &(idReg.tempSIDH),
                            tempCanMsg->frame.dlc, &(tempCanMsg->frame.data0));

    /* Verify the id reached the buffer before releasing the frame.
     *
     * The C3-B soak of 2026-12-22 caught frames on the wire carrying one
     * frame's arbitration id with another's payload and DLC: twice 0x145 went
     * out with 0x39D's five bytes, and the 0x39D that tick never appeared.
     * That is a load whose first bytes -- the four id registers -- were
     * dropped while the later ones landed, which is what the device does to a
     * buffer whose TXREQ is still set. The rotation above makes that rare, a
     * frame in 60 000 rather than C3d's 1 in 2 500, but it did not end it.
     *
     * **DLC, not the id.** C3i checked TXBnSIDH and counted zero over 300 s
     * while a corrupt frame still reached the wire -- `39D [7]` carrying
     * 0x38D's seven bytes, one in 30 000. That is the direction of the partial
     * write: the four id bytes DO land, and the DLC and data are what get
     * dropped, so reading the id back is blind to exactly this fault. Both
     * observed cases are caught by comparing DLC instead: the C3h frame held 5
     * where 8 was loaded, the C3i frame 7 where 5 was. TXBnDLC is TXBnCTRL+5.
     *
     * **This detects; it does not prevent.** By the time the mismatch is
     * visible the buffer's own TXREQ is already set from the frame that was
     * really sitting there, and that frame will go out with whatever id now
     * sits in its registers -- ours. Not issuing RTS does not call it back.
     * Preventing it needs the busy test to be right in the first place:
     * track which buffers are outstanding in software, cleared on the TX
     * complete interrupt, rather than asking TXBnCTRL and trusting the answer.
     * Can3TxBadId is here to measure the rate and settle the mechanism first.
     *
     * NOT covered either: the C3h soak also saw 0x105 keep its own id, DLC and
     * counter while its body came from elsewhere. Same DLC, so this check
     * cannot see it; that needs the data registers read back too.
     */
    if (MCP2515_Read_Byte((uint8_t)(ctrlReg[buffer] + 5)) !=
        tempCanMsg->frame.dlc) {
      canspiTxBadId++;
    }

    MCP2515_RequestToSend(rtsInst[buffer]);
    canspiTxRts++;

    return 1;
  }

  return 0;
}

uint8_t CANSPI_receive(uCAN_MSG *tempCanMsg) {
  uint8_t returnValue = 0;
  rx_reg_t rxReg;
  ctrl_rx_status_t rxStatus;

  rxStatus.ctrl_rx_status = MCP2515_Get_RxStatus();

  // check to see if we received a CAN message
  if (rxStatus.ctrlRx.rxBuffer != 0) {
    // check which buffer the CAN message is in
    if ((rxStatus.ctrlRx.rxBuffer == MSG_IN_RXB0) |
        (rxStatus.ctrlRx.rxBuffer == MSG_IN_BOTH_BUFFERS)) {
      MCP2515_Read_RxbSequence(MCP2515_READ_RXB0SIDH,
                               sizeof(rxReg.rx_reg_array), rxReg.rx_reg_array);
    } else if (rxStatus.ctrlRx.rxBuffer == MSG_IN_RXB1) {
      MCP2515_Read_RxbSequence(MCP2515_READ_RXB1SIDH,
                               sizeof(rxReg.rx_reg_array), rxReg.rx_reg_array);
    }

    if (rxStatus.ctrlRx.msgType == dEXTENDED_CAN_MSG_ID_2_0B) {
      tempCanMsg->frame.idType = (uint8_t)dEXTENDED_CAN_MSG_ID_2_0B;
      tempCanMsg->frame.id =
          convertReg2ExtendedCANid(rxReg.RxReg.RXBnEID8, rxReg.RxReg.RXBnEID0,
                                   rxReg.RxReg.RXBnSIDH, rxReg.RxReg.RXBnSIDL);
    } else {
      tempCanMsg->frame.idType = (uint8_t)dSTANDARD_CAN_MSG_ID_2_0B;
      tempCanMsg->frame.id =
          convertReg2StandardCANid(rxReg.RxReg.RXBnSIDH, rxReg.RxReg.RXBnSIDL);
    }

    tempCanMsg->frame.dlc = rxReg.RxReg.RXBnDLC;
    tempCanMsg->frame.data0 = rxReg.RxReg.RXBnD0;
    tempCanMsg->frame.data1 = rxReg.RxReg.RXBnD1;
    tempCanMsg->frame.data2 = rxReg.RxReg.RXBnD2;
    tempCanMsg->frame.data3 = rxReg.RxReg.RXBnD3;
    tempCanMsg->frame.data4 = rxReg.RxReg.RXBnD4;
    tempCanMsg->frame.data5 = rxReg.RxReg.RXBnD5;
    tempCanMsg->frame.data6 = rxReg.RxReg.RXBnD6;
    tempCanMsg->frame.data7 = rxReg.RxReg.RXBnD7;

    returnValue = 1;
  }
  return (returnValue);
}

uint8_t CANSPI_messagesInBuffer(void) {
  uint8_t messageCount = 0;

  ctrlStatus.ctrl_status = MCP2515_Read_Status();
  if (ctrlStatus.ctrl.RX0IF != 0) {
    messageCount++;
  }
  if (ctrlStatus.ctrl.RX1IF != 0) {
    messageCount++;
  }

  return (messageCount);
}

uint8_t CANSPI_isBussOff(void) {
  uint8_t returnValue = 0;

  errorStatus.error_flag_reg = MCP2515_Read_Byte(MCP2515_EFLG);

  if (errorStatus.ErrorF.TXBO == 1) {
    returnValue = 1;
  }

  return (returnValue);
}

uint8_t CANSPI_isRxErrorPassive(void) {
  uint8_t returnValue = 0;

  errorStatus.error_flag_reg = MCP2515_Read_Byte(MCP2515_EFLG);

  if (errorStatus.ErrorF.RXEP == 1) {
    returnValue = 1;
  }

  return (returnValue);
}

uint8_t CANSPI_isTxErrorPassive(void) {
  uint8_t returnValue = 0;

  errorStatus.error_flag_reg = MCP2515_Read_Byte(MCP2515_EFLG);

  if (errorStatus.ErrorF.TXEP == 1) {
    returnValue = 1;
  }

  return (returnValue);
}

uint32_t convertReg2ExtendedCANid(uint8_t tempRXBn_EIDH, uint8_t tempRXBn_EIDL,
                                  uint8_t tempRXBn_SIDH,
                                  uint8_t tempRXBn_SIDL) {
  uint32_t returnValue = 0;
  uint32_t ConvertedID = 0;
  uint8_t CAN_standardLo_ID_lo2bits;
  uint8_t CAN_standardLo_ID_hi3bits;

  CAN_standardLo_ID_lo2bits = (tempRXBn_SIDL & 0x03);
  CAN_standardLo_ID_hi3bits = (tempRXBn_SIDL >> 5);
  ConvertedID = (tempRXBn_SIDH << 3);
  ConvertedID = ConvertedID + CAN_standardLo_ID_hi3bits;
  ConvertedID = (ConvertedID << 2);
  ConvertedID = ConvertedID + CAN_standardLo_ID_lo2bits;
  ConvertedID = (ConvertedID << 8);
  ConvertedID = ConvertedID + tempRXBn_EIDH;
  ConvertedID = (ConvertedID << 8);
  ConvertedID = ConvertedID + tempRXBn_EIDL;
  returnValue = ConvertedID;
  return (returnValue);
}

uint32_t convertReg2StandardCANid(uint8_t tempRXBn_SIDH,
                                  uint8_t tempRXBn_SIDL) {
  uint32_t returnValue = 0;
  uint32_t ConvertedID;

  ConvertedID = (tempRXBn_SIDH << 3);
  ConvertedID = ConvertedID + (tempRXBn_SIDL >> 5);
  returnValue = ConvertedID;

  return (returnValue);
}

void convertCANid2Reg(uint32_t tempPassedInID, uint8_t canIdType,
                      id_reg_t *passedIdReg) {
  uint8_t wipSIDL = 0;

  if (canIdType == dEXTENDED_CAN_MSG_ID_2_0B) {
    // EID0
    passedIdReg->tempEID0 = 0xFF & tempPassedInID;
    tempPassedInID = tempPassedInID >> 8;

    // EID8
    passedIdReg->tempEID8 = 0xFF & tempPassedInID;
    tempPassedInID = tempPassedInID >> 8;

    // SIDL
    wipSIDL = 0x03 & tempPassedInID;
    tempPassedInID = tempPassedInID << 3;
    wipSIDL = (0xE0 & tempPassedInID) + wipSIDL;
    wipSIDL = wipSIDL + 0x08;
    passedIdReg->tempSIDL = 0xEB & wipSIDL;

    // SIDH
    tempPassedInID = tempPassedInID >> 8;
    passedIdReg->tempSIDH = 0xFF & tempPassedInID;
  } else {
    passedIdReg->tempEID8 = 0;
    passedIdReg->tempEID0 = 0;
    tempPassedInID = tempPassedInID << 5;
    passedIdReg->tempSIDL = 0xFF & tempPassedInID;
    tempPassedInID = tempPassedInID >> 8;
    passedIdReg->tempSIDH = 0xFF & tempPassedInID;
  }
}
