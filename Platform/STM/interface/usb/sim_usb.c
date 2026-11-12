#include "sim_usb.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>


#include "usbd_cdc_if.h"

static bool connected = false;

static SimToFcPacket last_state;
static FcToSimPacket out_command;

extern uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];
extern uint8_t recvDone;
extern uint32_t recvLen;

bool sim_usb_init() {
    return true;
}

bool sim_usb_recv_state(void) {
    if (recvDone==1){ //something waiting in buffer
        recvDone = 0;

        SimToFcPacket pkt;
        memcpy(&pkt, UserRxBufferFS, sizeof(pkt));
    
        if (recvLen != (int)sizeof(pkt)) {
            fprintf(stderr, "sim_link: dropping %d byte datagram (expected %d) "
                            "-- resync sim_link_protocol.h between the two repos?\r\n",
                    recvLen, (int)sizeof(pkt));
            return true;
        }

        if (!connected) {
            connected = true;
            printf("sim_link: simulator connected (t=%.3fs)\r\n", pkt.sim_time_s);
        }

        memcpy(&last_state, &pkt, sizeof(last_state));

        // Start each tick's reply from zero so stale fields never go out.
        memset(&out_command, 0, sizeof(out_command));

        if (pkt.sim_flags & SIM_FLAG_SHUTDOWN) {
            printf("sim_link: simulator requested shutdown at t=%.3fs\r\n",
                    pkt.sim_time_s);
            sim_usb_send_command();   // courtesy ack so the sim is not left blocking
            return false;
        }
    }
    return true;
}

bool sim_usb_send_command(void) {
   uint8_t code =  CDC_Transmit_FS((uint8_t*)&out_command, sizeof(out_command));
   if (code != USBD_OK){
        fprintf(stderr, "sim_usb: CDC_Transmit_FS failed (%d)\r\n", code);
        return false;
   }
   return true;
}

const SimToFcPacket* sim_usb_state(void) {
    return &last_state;
}

FcToSimPacket* sim_usb_command(void) {
    return &out_command;
}

bool sim_usb_is_connected(void) {
    return connected;
}

void sim_usb_shutdown(void) {
    connected = false;
}
