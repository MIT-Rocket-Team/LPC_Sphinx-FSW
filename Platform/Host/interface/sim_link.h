#ifndef __SIM_LINK_H__
#define __SIM_LINK_H__

// ---------------------------------------------------------------------------
// Host-only UDP link to the rocket simulator. Winsock2 on Windows, BSD sockets
// on macOS/Linux -- see sim_link_protocol.h for the wire format.
//
// Tick structure in host_main:
//
//     sim_link_init(0);
//     while (sim_link_recv_state()) {    // blocks until the sim sends tick N
//         loop_host_state_machine(&sm);  // algorithms read the cached sensors
//         sim_link_send_command();       // reply with what we decided
//     }
//     sim_link_shutdown();
//
// One exchange per tick, not one per sensor: every altimeter_read() in a tick
// sees the same coherent sim_time_s snapshot, and adding sensors later costs
// no extra round trips.
// ---------------------------------------------------------------------------

#include <stdbool.h>
#include <stdint.h>
#include "sim_link_protocol.h"

// Binds the UDP socket. port == 0 uses $SIM_LINK_PORT, else SIM_LINK_FC_PORT.
// Returns false (and explains on stderr) if the socket could not be bound.
bool sim_link_init(uint16_t port);

// Blocks until the sim sends a valid state packet, caches it, and remembers
// the sender so sim_link_send_command() knows where to reply.
// Returns false when the sim asked us to shut down or the socket died.
// Wrong-sized datagrams are dropped and logged rather than delivered.
bool sim_link_recv_state(void);

// Sends the outgoing command packet back to the sim that sent the last state.
bool sim_link_send_command(void);

// Latest sensor snapshot. Never NULL after a successful sim_link_recv_state();
// before the first one it reads as all-zero with sensor_valid == 0.
const SimToFcPacket* sim_link_state(void);

// Outgoing command frame for this tick -- algorithms and IO write into it and
// sim_link_send_command() ships it. Zeroed at the start of every tick.
FcToSimPacket* sim_link_command(void);

// True once at least one state packet has arrived.
bool sim_link_is_connected(void);

void sim_link_shutdown(void);

#endif
