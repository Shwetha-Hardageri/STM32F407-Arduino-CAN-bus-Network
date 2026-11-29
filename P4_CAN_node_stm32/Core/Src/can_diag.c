#include "can_diag.h"
#include "mcp2515_stm32.h"
#include <stdio.h>

/* EFLG bits */
#define EF_EWARN   0x01
#define EF_RXWAR   0x02
#define EF_TXWAR   0x04
#define EF_RXEP    0x08
#define EF_TXEP    0x10
#define EF_TXBO    0x20
#define EF_RX0OVR  0x40
#define EF_RX1OVR  0x80

#define TXREQ      0x08          /* TXB0CTRL bit 3 */

extern void dashboard_can_setup(void);   /* re-runs the CAN controller set-up (reset, bit timing, filters, normal mode) */

volatile uint32_t diag_busoff_count, diag_recover_count, diag_hard_count, diag_stale_aborts, diag_node_losses;

static BusState state = BUS_ACTIVE;
static uint8_t  eflg, tec, rec, txAllowed = 1, nodeMissing, thrLate, tempLate;
static uint32_t lastPoll, boSince, txPendSince, missSince;

uint8_t     diag_tx_allowed(void)    { return txAllowed; }
uint8_t     diag_node_missing(void)  { return nodeMissing; }
BusState    diag_state(void)         { return state; }
uint8_t     diag_eflg(void)          { return eflg; }

const char *diag_state_str(void)
{
    return state == BUS_OFF ? "BUS-OFF" : state == BUS_PASSIVE ? "ERR-PASSIVE" : "ERR-ACTIVE";
}

static void hard_recover(const char *why)
{
    diag_hard_count++;
    printf("[%lu ms] HARD RECOVERY (%s): controller reset and re-init\r\n", (unsigned long)HAL_GetTick(), why);
    dashboard_can_setup();        /* mcp_reset clears TEC/REC and the TX buffers */
    txPendSince = 0;
}

void diag_poll(uint8_t thrOk, uint8_t tempOk)
{
    uint32_t now = HAL_GetTick();
    if ((now - lastPoll) < DIAG_POLL_MS) return;
    lastPoll = now;

    eflg = mcp_read_reg(MCP_EFLG);
    tec  = mcp_read_reg(0x1C);
    rec  = mcp_read_reg(0x1D);

    /* ---- 1) bus state from the error flags ---- */
    BusState ns = (eflg & EF_TXBO) ? BUS_OFF : (eflg & (EF_TXEP | EF_RXEP)) ? BUS_PASSIVE : BUS_ACTIVE;
    if (ns != state) {
        printf("[%lu ms] BUS STATE %s -> %s   EFLG=0x%02X TEC=%u REC=%u\r\n", (unsigned long)now,
               diag_state_str(), ns == BUS_OFF ? "BUS-OFF" : ns == BUS_PASSIVE ? "ERR-PASSIVE" : "ERR-ACTIVE",
               eflg, tec, rec);
        if (ns == BUS_OFF) {
            diag_busoff_count++;
            boSince   = now;
            txAllowed = 0;                                   /* stop queuing frames */
            mcp_bit_modify(MCP_TXB0CTRL, TXREQ, 0);          /* drop the pending frame, it would be stale */
        } else if (state == BUS_OFF) {
            diag_recover_count++;
            txAllowed = 1;
            printf("[%lu ms] bus-off RECOVERED after %lu ms (hardware recovery: 128 x 11 recessive bits)\r\n",
                   (unsigned long)now, (unsigned long)(now - boSince));
        }
        state = ns;
    }
    if (state == BUS_OFF && (now - boSince) >= DIAG_BUSOFF_HARD_MS) {
        hard_recover("bus-off did not clear by itself");
        boSince = now;                                        /* try again after another timeout */
    }

    /* ---- 2) stale frame: nobody ACKs, so the frame sits in TXB0 and retries forever ---- */
    if (mcp_read_reg(MCP_TXB0CTRL) & TXREQ) {
        if (!txPendSince) txPendSince = now;
        else if ((now - txPendSince) >= DIAG_STALE_TX_MS && state != BUS_OFF) {
            mcp_bit_modify(MCP_TXB0CTRL, TXREQ, 0);
            diag_stale_aborts++;
            txPendSince = 0;
            printf("[%lu ms] stale TX frame aborted (no ACK for %u ms)  TEC=%u\r\n", (unsigned long)now,
                   DIAG_STALE_TX_MS, tec);
        }
    } else {
        txPendSince = 0;
    }

    /* ---- 3) sensor node timeout: no 0x100 within 150 ms or no 0x200 within 300 ms (3 x cycle) ---- */
    uint8_t late = (now > 1000) && (!thrOk || !tempOk);
    if (late && !nodeMissing) {
        nodeMissing = 1; missSince = now; diag_node_losses++;
        printf("[%lu ms] SENSOR NODE MISSING (%s%s overdue)\r\n", (unsigned long)now,
               !thrOk ? "0x100 " : "", !tempOk ? "0x200 " : "");
    } else if (!late && nodeMissing) {
        nodeMissing = 0;
        printf("[%lu ms] sensor node BACK after %lu ms\r\n", (unsigned long)now, (unsigned long)(now - missSince));
    }
    thrLate = !thrOk; tempLate = !tempOk;
}

void diag_key(int k)
{
    if (k == '8') {
        uint8_t intf = mcp_read_reg(MCP_CANINTF);
        printf("[%lu ms] DIAG: EFLG=0x%02X [%s%s%s%s%s%s%s%s] TEC=%u REC=%u CANINTF=0x%02X (ERRIF=%u MERRF=%u)\r\n",
        	   (unsigned long)HAL_GetTick(),
               eflg,
               (eflg & EF_EWARN)  ? "EWARN "  : "", (eflg & EF_RXWAR) ? "RXWAR " : "",
               (eflg & EF_TXWAR)  ? "TXWAR "  : "", (eflg & EF_RXEP)  ? "RXEP "  : "",
               (eflg & EF_TXEP)   ? "TXEP "   : "", (eflg & EF_TXBO)  ? "TXBO "  : "",
               (eflg & EF_RX0OVR) ? "RX0OVR " : "", (eflg & EF_RX1OVR) ? "RX1OVR " : "",
               tec, rec, intf, (intf >> 5) & 1u, (intf >> 7) & 1u);
        printf("DIAG: state=%s busoff=%lu recovered=%lu hard=%lu stale_aborts=%lu node_losses=%lu thrLate=%u tempLate=%u\r\n",
               diag_state_str(), (unsigned long)diag_busoff_count, (unsigned long)diag_recover_count,
               (unsigned long)diag_hard_count, (unsigned long)diag_stale_aborts, (unsigned long)diag_node_losses,
               thrLate, tempLate);
    } else if (k == '9') {
        hard_recover("manual, key 9");
    }
}
