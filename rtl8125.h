//              ---- rtl8125.h ----
// this source code (making up part of the rtl8125 driver)
// is copyright 2026 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

#ifndef rtl8125_h
#define rtl8125_h

#include <pthread.h>
#include "sys/types.h"
#include "extra/threads.h"
#include "net/net.h"
#include "net/driver.h"

// Realtek doesn't publish how this works. What the registers are, and what has to be put in them, is from
// OpenBSD's driver (rge)
#define RTL_VENDOR 0x10EC
#define RTL_DEVICE 0x8125

#define MAC_LOW     0x00 // (4 bytes: these and those after them say how big they are)
#define MAC_HIGH    0x04 // (4)
#define MULTICASTS  0x08 // (4, twice: which to receive)
#define TX_LOW      0x20 // (4: where the descriptors are)
#define TX_HIGH     0x24 // (4)
#define COMMAND     0x37 // (1)
#define INT_MASK    0x38 // (4)
#define INT_STATUS  0x3C // (4: writing 1s clears them)
#define TX_CONFIG   0x40 // (4)
#define RX_CONFIG   0x44 // (4)
#define TX_FETCH    0x57 // (1: how many descriptors to get at once)
#define TIMER_INT0  0x58 // (4: and the next three)
#define TIMER_INT1  0x5C
#define TIMER_INT2  0x8C
#define TIMER_INT3  0xF4
#define LOCK        0x50 // (1: the CONFIGs can't be changed without this)
#define CONFIG1     0x52 // (1)
#define CONFIG2     0x53 // (1)
#define CONFIG5     0x56 // (1)
#define LINK        0x6C // (4)
#define POWER       0x6F // (1)
#define TX_START    0x90 // (2)
#define MAC_OCP     0xB0 // (4: registers inside the part that has the packets)
#define PHY_OCP     0xB8 // (4: and in the part that's connected to the wire)
#define TAKEN       0xD2 // (2, and the MCU is half of it)
#define MCU         0xD3 // (1)
#define RX_MAX      0xDA // (2)
#define CPLUS       0xE0 // (2)
#define RX_LOW      0xE4 // (4)
#define RX_HIGH     0xE8 // (4)
#define PHY_POWER   0xF2 // (1)
#define INT_DELAYS  0xA00 // (4 each: how long to keep interrupts back for)
#define INT_DELAY_COUNT 64
#define MAC_LOW_COPY  0x19E0 // (what it's switched on with. 4)
#define MAC_HIGH_COPY 0x19E4 // (2)
#define RSS         0x4500 // (4: several queues)
#define RX_QUEUES   0x4800 // (2)
#define REGISTERS   0x5000 // (how much of its memory we use)

#define COMMAND_TX      0x04
#define COMMAND_RX      0x08
#define COMMAND_RESET   0x10
#define COMMAND_STOP    0x80

#define INT_RX_OK       0x0001
#define INT_RX_ERROR    0x0002
#define INT_TX_OK       0x0004
#define INT_TX_ERROR    0x0008
#define INT_RX_NONE     0x0010 // there weren't any receive descriptors
#define INT_LINK        0x0020
#define INT_RX_FULL     0x0040
#define INT_ALL (INT_RX_OK | INT_RX_ERROR | INT_TX_OK | INT_TX_ERROR | INT_RX_NONE | INT_LINK | INT_RX_FULL)

#define TX_CONFIG_VERSION(c) ((c) >> 20 & 0x7CF) // which one it is
#define VERSION_A       0x609 // the RTL8125A: the only one that we know
#define TX_CONFIG_USUAL 0x03000700 // (as much as it wants at once, and the usual gap between packets)
#define RX_CONFIG_USUAL 0x40000700
#define RX_CONFIG_WHO   0x0000003F
#define RX_CONFIG_OURS  0x00000002
#define RX_CONFIG_BROADCASTS 0x00000008

#define LOCK_OPEN       0xC0
#define CONFIG1_SLOWER  0x10
#define CONFIG2_CLOCK   0x80 // (it can turn its PCI clock off)
#define CONFIG5_PME     0x01

#define LINK_FULL       0x0001
#define LINK_UP         0x0002
#define LINK_10         0x0004
#define LINK_100        0x0008
#define LINK_1000       0x0010
#define LINK_2500       0x0400

#define MCU_RX_EMPTY    0x10
#define MCU_TX_EMPTY    0x20
#define MCU_OTHERS      0x80 // (something else is using it, as when it wakes the computer)
#define TAKEN_YES       0x0200 // (it has stopped what it was doing)
#define PHY_POWER_GATE  0x08 // (don't receive)

#define OCP_BUSY        0x80000000

// In the part that's connected to the wire. (The first three are the same for every maker's)
#define PHY_CONTROL     0xA400
#define PHY_ADVERTISE   0xA408
#define PHY_GIGABIT     0xA412
#define PHY_STATE       0xA420
#define PHY_FASTER      0xA5D4
#define PHY_CONTROL_ON  0x1000 // (it finds out what the other end can do)
#define PHY_CONTROL_RESTART 0x1200 // (and does that again now)
#define PHY_ADVERTISE_ALL 0x0DE1 // (10 and 100, both ways, and pauses)
#define PHY_GIGABIT_FULL 0x0200
#define PHY_FASTER_2500 0x0080
#define PHY_STATE_READY 3

struct descriptor {
	u32 status;
	u32 options;
	u64 address;
};
// status, whose last 14 bits are how long it is
#define DESC_OURS   0x80000000u // (it's the card's)
#define DESC_END    0x40000000u // the last one
#define DESC_FIRST  0x20000000u // the start of a packet
#define DESC_LAST   0x10000000u // the end of it
#define DESC_ERROR  0x00200000u // (when receiving)
#define DESC_LENGTH 0x00003FFFu

#define CRC_SIZE 4 // (what it receives has one)
#define NORMAL_PACKET 1500
#define MIN_PACKET 60 // (without that)

#define RX_COUNT 64
#define TX_COUNT 32
#define BUFFER_SIZE 2048

// The memory that it shares with the card
struct shared {
	volatile struct descriptor rx[RX_COUNT] __attribute__((aligned(256)));
	volatile struct descriptor tx[TX_COUNT] __attribute__((aligned(256)));
	u8 rx_data[RX_COUNT][BUFFER_SIZE] __attribute__((aligned(16)));
	u8 tx_data[TX_COUNT][BUFFER_SIZE];
};

struct nic {
	u32 id; // what devmgr calls this device
	bool ready; // is it working yet ?
	u32 net_id; // what net calls it (0: net doesn't know about it yet)
	pthread_mutex_t lock; // (its interrupts have a thread, and packets to send don't come from that)
	pointer base; // where its registers are
	volatile u8 *registers;
	u8 irq;
	u8 mac[6];
	struct shared *shared;
	u32 physical; // where the card finds that
	unsigned rx_next; // the descriptor that the next packet will be in
	// How many packets have been queued, and how many of those are done
	unsigned tx_queue, tx_complete;
	union { // the last one
		net_data packet;
		u8 space[sizeof(net_data) + NET_MAX_PACKET];
	} received;
};

// Start one. (base and irq have to be set)
bool rtl8125_init(struct nic *n);

// It got a packet (this is in main.c)
void rtl8125_new_packet(struct nic *n, net_data *packet);

// Queue a packet to be sent. false: there isn't room for it
bool rtl8125_send_packet(struct nic *n, const void *packet, size_t length);

// Deal with everything that the card wants us to
void rtl8125_interrupt(struct nic *n);

#endif
