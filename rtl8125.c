//              ---- rtl8125.c ----
// this source code (making up part of the rtl8125 driver)
// is copyright 2026 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only AND ISC
// (the ISC part is from OpenBSD: its notice is below)

#include <stddef.h>
#include "sys/os.h"
#include "string.h"
#include "extra/diag.h"
#include "extra/dma.h"
#include "devmgr/devmgr.h"

#include "rtl8125.h"

static u8 read8(const struct nic *n, u32 reg){
	return n->registers[reg];
}

static u16 read16(const struct nic *n, u32 reg){
	return *(volatile u16 *)(n->registers + reg);
}

static u32 read32(const struct nic *n, u32 reg){
	return *(volatile u32 *)(n->registers + reg);
}

static void write8(const struct nic *n, u32 reg, u8 value){
	n->registers[reg] = value;
}

static void write16(const struct nic *n, u32 reg, u16 value){
	*(volatile u16 *)(n->registers + reg) = value;
}

static void write32(const struct nic *n, u32 reg, u32 value){
	*(volatile u32 *)(n->registers + reg) = value;
}

// Change only some of the bits in one
static void change8(const struct nic *n, u32 reg, u8 clear, u8 set){
	write8(n, reg, (read8(n, reg) & ~clear) | set);
}

// What's been written to memory has to be there before the card's told about it. (x86 writes
// in order: it's just the compiler that wouldn't)
static void barrier(void){
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
}

// ---- The registers inside it ----
static u16 mac_read(const struct nic *n, u16 reg){
	write32(n, MAC_OCP, (u32)(reg >> 1) << 16);
	return read32(n, MAC_OCP);
}

static void mac_write(const struct nic *n, u16 reg, u16 value){
	write32(n, MAC_OCP, OCP_BUSY | (u32)(reg >> 1) << 16 | value);
}

static void mac_change(const struct nic *n, u16 reg, u16 clear, u16 set){
	mac_write(n, reg, (mac_read(n, reg) & ~clear) | set);
}

// The one for the wire takes a while: it's busy until a write is done, and until a read isn't
static bool phy_wait(const struct nic *n, bool busy){
	for(int i = 0; i < 100000; i++){
		if(((read32(n, PHY_OCP) & OCP_BUSY) != 0) == busy){
			return true;
		}
	}
	printf("RTL8125: nic %u isn't answering\n", (unsigned)n->id);
	return false;
}

static u16 phy_read(const struct nic *n, u16 reg){
	write32(n, PHY_OCP, (u32)(reg >> 1) << 16);
	return phy_wait(n, true) ? read32(n, PHY_OCP) : 0;
}

static void phy_write(const struct nic *n, u16 reg, u16 value){
	write32(n, PHY_OCP, OCP_BUSY | (u32)(reg >> 1) << 16 | value);
	phy_wait(n, false);
}

static void phy_change(const struct nic *n, u16 reg, u16 clear, u16 set){
	phy_write(n, reg, (phy_read(n, reg) & ~clear) | set);
}

// ---- Packets ----
// Which packets has it finished with ?
static void sent(struct nic *n){
	while(n->tx_complete != n->tx_queue && !(n->shared->tx[n->tx_complete % TX_COUNT].status & DESC_OURS)){
		n->tx_complete++;
	}
}

static bool queue_packet(struct nic *n, const void *packet, size_t length){
	const unsigned i = n->tx_queue % TX_COUNT;
	sent(n); // (its interrupt could be on the way)
	if(n->tx_queue - n->tx_complete >= TX_COUNT){
		printf("RTL8125: too many packets at once\n");
		return false;
	}
	if(length == 0 || length > NET_MAX_PACKET){
		printf("RTL8125: can't send a packet of %u bytes\n", (unsigned)length);
		return false;
	}
	memcpy(n->shared->tx_data[i], packet, length);
	if(length < MIN_PACKET){ // (it doesn't always get this right itself)
		memset(n->shared->tx_data[i] + length, 0, MIN_PACKET - length);
		length = MIN_PACKET;
	}
	volatile struct descriptor *d = &n->shared->tx[i];
	d->options = 0;
	barrier();
	d->status = DESC_OURS | DESC_FIRST | DESC_LAST | (i == TX_COUNT - 1 ? DESC_END : 0) | length;
	barrier();
	n->tx_queue++;
	write16(n, TX_START, 1);
	return true;
}

bool rtl8125_send_packet(struct nic *n, const void *packet, size_t length){
	pthread_mutex_lock(&n->lock);
	bool queued = queue_packet(n, packet, length);
	pthread_mutex_unlock(&n->lock);
	return queued;
}

// Let the card have a receive descriptor
static void give(struct nic *n, unsigned i){
	volatile struct descriptor *d = &n->shared->rx[i];
	d->options = 0;
	barrier();
	d->status = DESC_OURS | (i == RX_COUNT - 1 ? DESC_END : 0) | BUFFER_SIZE;
}

static void received(struct nic *n){
	u32 status;
	while(!((status = n->shared->rx[n->rx_next].status) & DESC_OURS)){
		barrier();
		const size_t length = status & DESC_LENGTH;
		// (a packet that needs more than one is longer than net wants)
		if((status & DESC_FIRST) && (status & DESC_LAST) && !(status & DESC_ERROR) && length > CRC_SIZE
				&& length - CRC_SIZE <= NET_MAX_PACKET && n->net_id != 0){
			net_data *packet = &n->received.packet;
			memcpy(packet->data, n->shared->rx_data[n->rx_next], length - CRC_SIZE);
			packet->length = length - CRC_SIZE;
			rtl8125_new_packet(n, packet);
		}
		give(n, n->rx_next);
		n->rx_next = (n->rx_next + 1) % RX_COUNT;
	}
}

static void print_link(const struct nic *n){
	const u32 link = read32(n, LINK);
	if(!(link & LINK_UP)){
		printf("RTL8125: nic %u hasn't got a link\n", (unsigned)n->id);
		return;
	}
	const unsigned speed = (link & LINK_2500) ? 2500 : (link & LINK_1000) ? 1000 : (link & LINK_100) ? 100 : 10;
	printf("RTL8125: nic %u has a link: %u Mb/s%s\n", (unsigned)n->id, speed,
		(link & LINK_FULL) ? "" : ", one way at a time");
}

void rtl8125_interrupt(struct nic *n){
	u32 why;
	pthread_mutex_lock(&n->lock);
	while((why = read32(n, INT_STATUS) & INT_ALL) != 0){ // (0: it was for another device)
		write32(n, INT_STATUS, why); // (before looking, so that what comes after that isn't missed)
		sent(n);
		received(n);
		if(why & INT_LINK){
			print_link(n);
		}
	}
	pthread_mutex_unlock(&n->lock);
}

// ---- Starting it ----
static bool reset(const struct nic *n){
	write32(n, INT_MASK, 0);
	write32(n, INT_STATUS, 0xFFFFFFFF);
	write32(n, RX_CONFIG, read32(n, RX_CONFIG) & ~RX_CONFIG_WHO);
	change8(n, PHY_POWER, 0, PHY_POWER_GATE);
	change8(n, COMMAND, 0, COMMAND_STOP);
	const u8 empty = MCU_RX_EMPTY | MCU_TX_EMPTY;
	for(int i = 0; i < 20 && (read8(n, MCU) & empty) != empty; i++){
		thread_sleep(10);
	}
	write8(n, COMMAND, COMMAND_RESET);
	for(int i = 0; i < 100; i++){
		thread_sleep(1);
		if(!(read8(n, COMMAND) & COMMAND_RESET)){
			return true;
		}
	}
	return false;
}

// What take and set_up_mac do is what OpenBSD's driver (rge) does with an RTL8125A, less what's for saving power, for
// several queues and for the other versions. This is its notice:
/*
 * Copyright (c) 2019, 2020, 2023-2026
 *	Kevin Lo <kevlo@openbsd.org>
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

static void wait_taken(const struct nic *n){
	for(int i = 0; i < 10 && !(read16(n, TAKEN) & TAKEN_YES); i++){
		thread_sleep(1);
	}
}

// It could have been left ready to wake the computer. Take it back from that
static void take(const struct nic *n){
	change8(n, MCU, MCU_OTHERS, 0);
	mac_change(n, 0xE8DE, 0x4000, 0);
	wait_taken(n);
	mac_write(n, 0xC0AA, 0x06BE); // (when to say that there's no more room)
	mac_write(n, 0xC0A6, (14125 + NORMAL_PACKET) >> 4);
	mac_write(n, 0xC01E, 0x5555);
	wait_taken(n);
}

// Its own MAC, whatever's been put where it looks for that since then. (Put it back there too)
static void get_mac(struct nic *n){
	const u32 low = read32(n, MAC_LOW_COPY), high = read16(n, MAC_HIGH_COPY);
	write8(n, LOCK, LOCK_OPEN);
	write32(n, MAC_HIGH, high);
	write32(n, MAC_LOW, low);
	write8(n, LOCK, 0);
	for(int i = 0; i < 4; i++){
		n->mac[i] = low >> (i * 8);
	}
	n->mac[4] = high;
	n->mac[5] = high >> 8;
}

// (nobody but Realtek knows what most of these are)
static void set_up_mac(const struct nic *n){
	write8(n, LOCK, LOCK_OPEN);
	change8(n, CONFIG2, CONFIG2_CLOCK, 0); // (it can miss packets when it saves power)
	change8(n, CONFIG5, CONFIG5_PME, 0);
	mac_change(n, 0xD40A, 0x0010, 0);
	write16(n, 0x382, 0x221B);
	write32(n, RSS, 0); // (one queue)
	write16(n, RX_QUEUES, read16(n, RX_QUEUES) & ~0x001C);
	change8(n, CONFIG1, CONFIG1_SLOWER, 0);
	mac_write(n, 0xC140, 0xFFFF);
	mac_write(n, 0xC142, 0xFFFF);
	mac_change(n, 0xEB58, 0x0001, 0); // (OpenBSD sets this: its descriptors are twice as long as ours)
	mac_change(n, 0xE614, 0x0700, 0x0300);
	mac_change(n, 0xE63E, 0x0C00, 0);
	mac_change(n, 0xE63E, 0x0030, 0x0020);
	mac_change(n, 0xC0B4, 0x0001, 0);
	mac_change(n, 0xC0B4, 0, 0x0001);
	mac_change(n, 0xC0B4, 0, 0x000C);
	mac_change(n, 0xEB6A, 0x00FF, 0x0033);
	mac_change(n, 0xEB50, 0x03E0, 0x0040);
	mac_change(n, 0xE056, 0x00F0, 0);
	write8(n, TX_FETCH, 0x10);
	mac_change(n, 0xE040, 0x1000, 0);
	mac_change(n, 0xEA1C, 0x0003, 0x0001);
	mac_write(n, 0xE0C0, 0x4400);
	mac_change(n, 0xE052, 0x0088, 0x0060);
	mac_change(n, 0xD430, 0x0FFF, 0x045F);
	change8(n, MCU, 0, 0x01);
	mac_change(n, 0xE080, 0x0002, 0);
	mac_change(n, 0xEA1C, 0x0004, 0);
	mac_change(n, 0xEB54, 0, 0x0001); // (forget which packets it was told to look for)
	thread_sleep(1);
	mac_change(n, 0xEB54, 0x0001, 0);
	write16(n, 0x1880, read16(n, 0x1880) & ~0x0030);
	static const u32 timers[] = { TIMER_INT0, TIMER_INT1, TIMER_INT2, TIMER_INT3 };
	for(size_t i = 0; i < sizeof(timers) / sizeof(timers[0]); i++){
		write32(n, timers[i], 0);
	}
	for(u32 i = 0; i < INT_DELAY_COUNT; i++){
		write32(n, INT_DELAYS + i * 4, 0);
	}
	mac_change(n, 0xC0AC, 0, 0x1F80);
	mac_write(n, 0xE098, 0xC302);
	mac_change(n, 0xE032, 0x0003, 0);
	mac_change(n, 0xE092, 0x00FF, 0);
	write8(n, LOCK, 0);
}

// Turn on the part that's connected to the wire, and have it find out what the other end can do
static void start_link(const struct nic *n){
	change8(n, POWER, 0, 0xC0);
	phy_write(n, PHY_CONTROL, PHY_CONTROL_ON);
	for(int i = 0; i < 100 && (phy_read(n, PHY_STATE) & 7) != PHY_STATE_READY; i++){
		thread_sleep(10);
	}
	phy_write(n, PHY_ADVERTISE, PHY_ADVERTISE_ALL);
	phy_change(n, PHY_GIGABIT, 0x0300, PHY_GIGABIT_FULL);
	phy_change(n, PHY_FASTER, 0, PHY_FASTER_2500);
	phy_write(n, PHY_CONTROL, PHY_CONTROL_RESTART);
}

static void start_packets(struct nic *n){
	for(unsigned i = 0; i < RX_COUNT; i++){
		n->shared->rx[i].address = n->physical + offsetof(struct shared, rx_data) + i * BUFFER_SIZE;
		give(n, i);
	}
	for(unsigned i = 0; i < TX_COUNT; i++){
		n->shared->tx[i].address = n->physical + offsetof(struct shared, tx_data) + i * BUFFER_SIZE;
		n->shared->tx[i].status = (i == TX_COUNT - 1) ? DESC_END : 0;
	}
	barrier();
	write16(n, RX_MAX, BUFFER_SIZE);
	write16(n, CPLUS, 0);
	write32(n, TX_HIGH, 0);
	write32(n, TX_LOW, n->physical + offsetof(struct shared, tx));
	write32(n, RX_HIGH, 0);
	write32(n, RX_LOW, n->physical + offsetof(struct shared, rx));
	change8(n, PHY_POWER, PHY_POWER_GATE, 0);
	write8(n, COMMAND, COMMAND_TX | COMMAND_RX);
	write32(n, TX_CONFIG, TX_CONFIG_USUAL);
	write32(n, MULTICASTS, 0);
	write32(n, MULTICASTS + 4, 0);
	write32(n, RX_CONFIG, RX_CONFIG_USUAL | RX_CONFIG_OURS | RX_CONFIG_BROADCASTS);
}

bool rtl8125_init(struct nic *n){
	printf("RTL8125: registers @ 0x%x, irq = %u\n", (unsigned)n->base, n->irq);
	if(pthread_mutex_init(&n->lock, NULL) != 0){
		printf("RTL8125: FAILURE making a lock\n");
		return false;
	}
	n->registers = palloc(n->base, REGISTERS);
	if(n->registers == NULL){
		printf("RTL8125: FAILURE getting its registers\n");
		return false;
	}
	const u32 config = read32(n, TX_CONFIG);
	if(config == 0xFFFFFFFF || !reset(n)){
		printf("RTL8125: FAILURE resetting the card\n");
		return false;
	}
	devmgr_dev_was_reset(n->id);
	if(TX_CONFIG_VERSION(config) != VERSION_A){
		// (the others need different numbers from us)
		printf("RTL8125: FAILURE, it's version 0x%x, and we only know 0x%x\n", (unsigned)TX_CONFIG_VERSION(config), VERSION_A);
		return false;
	}
	take(n);
	get_mac(n);
	n->shared = dma_alloc(sizeof(struct shared), &n->physical);
	if(n->shared == NULL){
		printf("RTL8125: FAILURE getting memory for the card\n");
		return false;
	}
	set_up_mac(n);
	start_packets(n);
	start_link(n);
	write32(n, INT_STATUS, 0xFFFFFFFF);
	write32(n, INT_MASK, INT_ALL);
	printf("RTL8125: its MAC is %02x:%02x:%02x:%02x:%02x:%02x\n",
		n->mac[0], n->mac[1], n->mac[2], n->mac[3], n->mac[4], n->mac[5]);
	print_link(n);
	return true;
}
