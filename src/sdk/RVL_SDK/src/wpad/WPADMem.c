#include <revolution/wpad/WPADMem.h>
#include "WPADMem.h"

/*******************************************************************************
 * headers
 */

#include <types.h>

#include "WPAD.h"

#include <revolution/os/OSInterrupt.h>

/*******************************************************************************
 * functions
 */

void WPADiClearMemBlock(WPADChannel chan) {
    wpad_cb_st *p_wpd = __rvl_p_wpadcb[chan];

    p_wpd->memBlock.busy = 0;
    p_wpd->memBlock.data = 0;
    p_wpd->memBlock.len = 0;
    p_wpd->memBlock.addr = 0;
    p_wpd->memBlock.cb = NULL;
}

WPADResult WPADWriteExtReg(
    WPADChannel chan,
    const void *data,
    u16 length,
    WPADExtRegType extReg,
    u16 address,
    WPADCallback cb
) {
    wpad_cb_st *p_wpd = __rvl_p_wpadcb[chan];

    BOOL success;
    BOOL intrStatus;
    BOOL handshakeFinished;

    WPADResult status = WPAD_ESUCCESS;

    intrStatus = OSDisableInterrupts();

    status = p_wpd->status;
    handshakeFinished = p_wpd->handshakeFinished;

    OSRestoreInterrupts(intrStatus);

    if (status == WPAD_ENODEV)
        goto end;

    if (!handshakeFinished) {
        status = WPAD_ECOMM;
        goto end;
    }

    u32 finalAddress = (address & 0xffff) | (extReg << 16) | (1 << 26);

    success = WPADiSendWriteData(&p_wpd->stdCmdQueue, data, length, finalAddress, cb);
    status = success ? WPAD_CESUCCESS : WPAD_CECOMM;

end:
    if (status != WPAD_ESUCCESS && cb)
        (*cb)(chan, status);

    return status;
}
