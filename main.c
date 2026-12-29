//              ---- main.c ----
// this source code (making up part of the rtl8125 driver)
// is copyright 2026 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

#include "sys/os.h"
#include "stdlib.h"
#include "string.h"
#include "extra/threads.h"
#include "extra/diag.h"
#include "devmgr/devmgr.h"
#include "net/net.h"
#include "net/driver.h"

#include "rtl8125.h"

// Any of the packets that devmgr or net sends
union packet {
	devmgr_packet header;
	devmgr_driver_find_device device;
	devmgr_device_get_info info;
	devmgr_driver_engine_connect engine;
	net_ident ident;
	net_data data;
	u8 space[sizeof(net_data) + NET_MAX_PACKET];
};

static struct nic **nics;
static size_t nic_count = 0;
static cap_id net_cap = { 0 }; // the engine that has us

static struct nic *add_nic(u32 id){
	struct nic **t = realloc(nics, sizeof(struct nic *) * (nic_count + 1));
	if(t == NULL){
		return NULL;
	}
	nics = t;
	struct nic *nn = calloc(1, sizeof(struct nic));
	if(nn != NULL){
		nn->id = id;
		nics[nic_count++] = nn;
	}
	return nn;
}

static struct nic *find_nic(u32 id){
	for(size_t i = 0; i < nic_count; i++){
		if(nics[i]->id == id){
			return nics[i];
		}
	}
	return NULL;
}

// Ask devmgr something about a device
static void get_info(const struct nic *nn, devmgr_info_type what, u32 extra){
	if(!devmgr_dev_get_info(nn->id, what, extra)){
		printf("RTL8125: FAILURE asking devmgr about it\n");
	}
}

#define THREAD_STACK 0x4000

// Each one's interrupts have a thread
static void interrupts(void *param){
	struct nic *nn = param;
	while(wait_irq(nn->irq)){
		rtl8125_interrupt(nn);
	}
	printf("RTL8125: FAILURE, can't wait for IRQ %u\n", nn->irq);
}

// devmgr has found us a device
static void device_found(const devmgr_driver_find_device *ddfd){
	struct nic *nn = add_nic(ddfd->Did);
	if(nn == NULL){
		printf("RTL8125: no memory\n");
		return;
	}
	printf("RTL8125: found a nic (%u)\n", nn->id);
	get_info(nn, devmgr_mem, 0); // (and its irq after that)
}

// Tell net about one that works
static void tell_net(const struct nic *nn){
	net_ident ni = {
		.header = { NET_IDENT_DEVICE, sizeof(ni) - sizeof(net_packet) },
		.drivid = nn->id,
	};
	memcpy(ni.mac, nn->mac, sizeof(ni.mac));
	if(!ipc_reply(net_cap, &ni, sizeof(ni), NULL, 0)){
		printf("RTL8125: couldn't talk to net\n");
	}
}

// net has us now
static void engine_connected(cap_id cap){
	net_cap = cap;
	for(size_t i = 0; i < nic_count; i++){
		if(nics[i]->ready){
			tell_net(nics[i]);
		}
	}
}

void rtl8125_new_packet(struct nic *nn, net_data *nd){
	nd->header.type = NET_PACKET_RECV;
	nd->header.data_length = sizeof(net_data) - sizeof(net_packet) + nd->length;
	nd->id = nn->net_id;
	if(!net_give_packet(net_cap, nd)){
		printf("RTL8125: couldn't give net a packet\n");
	}
}

static void handle_net_message(const union packet *p, size_t size){
	if(size == sizeof(p->ident) && p->header.type == NET_IDENT_DEVICE){
		struct nic *nn = find_nic(p->ident.drivid);
		if(nn != NULL){
			nn->net_id = p->ident.netid;
			printf("RTL8125: net's id for nic %u is %u\n", (unsigned)nn->id, (unsigned)nn->net_id);
		}
	}else if(size >= sizeof(p->data) && p->header.type == NET_PACKET_SEND && p->data.length <= size - sizeof(p->data)){
		struct nic *nn = find_nic(p->data.id);
		if(nn != NULL && nn->ready){
			rtl8125_send_packet(nn, p->data.data, p->data.length);
		}
	}else{
		printf("RTL8125: not sure about 0x%x\n", (unsigned)p->header.type);
	}
}

// devmgr has told us something about one
static void got_info(const devmgr_device_get_info *ddgi){
	struct nic *nn = find_nic(ddgi->Did);
	if(nn == NULL){
		printf("RTL8125: something is wrong, i dont know about device %u\n", ddgi->Did);
		return;
	}
	if(ddgi->dit == devmgr_mem && nn->base == 0 && ddgi->info.start != 0){
		nn->base = ddgi->info.start;
		get_info(nn, devmgr_irq, DEVMGR_IRQ_MESSAGE);
	}else if(ddgi->dit == devmgr_irq && nn->base != 0 && nn->irq == 0 && ddgi->info.start != 0){
		nn->irq = ddgi->info.start;
		if(!rtl8125_init(nn)){
			return;
		}
		if(create_thread(interrupts, nn, THREAD_STACK).id == 0){
			printf("RTL8125: FAILURE starting a thread\n");
			return;
		}
		nn->ready = true;
		if(net_cap.id != 0){
			tell_net(nn);
		}
	}else{
		printf("RTL8125: not sure what to do with %u\n", ddgi->dit);
	}
}

int main(void){
	static union packet p;
	size_t s;
	if(!devmgr_driv_init("RTL8125", "Ethernet", "Networking") || !devmgr_driv_find_devices(RTL_VENDOR, RTL_DEVICE)){
		printf("RTL8125: FAILURE telling devmgr about us\n");
		return 1;
	}
	printf("RTL8125: started\n");
	while(1){
		cap_id from = { CAP_ALL };
		s = ipc_recv(&from, &p, sizeof(p), NULL, 0, true);
		if(s < sizeof(p.header)){
			continue; // (NPM's doesn't wait)
		}
		if(from.id != devmgr_get_cap().id){
			if(from.id == net_cap.id){
				handle_net_message(&p, s);
			}
			continue;
		}
		if(s == sizeof(p.device) && p.header.type == DEVMGR_DRIVER_FIND_DEVICE){
			device_found(&p.device);
		}else if(s == sizeof(p.info) && p.header.type == DEVMGR_DEVICE_GET_INFO){
			got_info(&p.info);
		}else if(s == sizeof(p.engine) && p.header.type == DEVMGR_DRIVER_ENGINE_CONNECT){
			engine_connected(p.engine.cap);
		}else{
			printf("RTL8125: not handling 0x%x atm\n", p.header.type);
		}
	}
}
