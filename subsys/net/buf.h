/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Packet buffers: one frame each, taken from the receive or the transmit pool so that a flood of
// received frames cannot take the buffers replies need. Headers are pushed in front of the data
// on the way out and pulled off it on the way in. Used from the network thread only.

enum pbl_net__buf_pool {
  PBL_NET__BUF_RX,
  PBL_NET__BUF_TX,
};

// The checksums of the packet are left zero, for the controller to insert
#define PBL_NET__BUF_TX_CSUM 0x01U

// Whose bytes a buffer holds: its own, or those of a buffer the controller lent
enum pbl_net__buf_loan {
  PBL_NET__BUF_OWN,
  PBL_NET__BUF_LOAN_RX,
  PBL_NET__BUF_LOAN_TX,
};

struct pbl_net__buf {
  struct pbl_net__buf *next;
  uint8_t *base;
  uint16_t size;
  uint16_t off;
  uint16_t len;
  uint8_t pool;
  uint8_t flags;
  uint8_t loan;
  uint32_t loan_id;
  uint8_t data[CONFIG_NET_BUF_SIZE];
};

// Gives a lent buffer back to the controller, for pbl_net__buf_free(). Defined by the interface.
void pbl_net__buf_loan_release(struct pbl_net__buf *b);

// Puts the bytes of a new transmit buffer in one the controller lends, if it does. Defined by the
// interface.
void pbl_net__buf_loan_tx(struct pbl_net__buf *b);

// Moves the bytes of a lent buffer into its own, giving the loan back: for a buffer kept a while.
void pbl_net__buf_own(struct pbl_net__buf *b);

void pbl_net__buf_init(void);

// Returns NULL when the pool is empty. The data starts @p headroom bytes in, empty.
struct pbl_net__buf *pbl_net__buf_alloc(enum pbl_net__buf_pool pool, size_t headroom);

void pbl_net__buf_free(struct pbl_net__buf *b);

// Number of free buffers of a pool.
size_t pbl_net__buf_available(enum pbl_net__buf_pool pool);

static inline uint8_t *pbl_net__buf_data(struct pbl_net__buf *b) {
  return &b->base[b->off];
}

// Makes room for @p n bytes in front of the data. Returns them, or NULL without enough headroom.
uint8_t *pbl_net__buf_push(struct pbl_net__buf *b, size_t n);

// Appends @p n bytes to the data. Returns them, or NULL without enough room.
uint8_t *pbl_net__buf_put(struct pbl_net__buf *b, size_t n);

// Drops @p n bytes off the front of the data. Returns false, leaving it as it is, if it is shorter.
bool pbl_net__buf_pull(struct pbl_net__buf *b, size_t n);

// Shortens the data to @p len bytes. Returns false, leaving it as it is, if it is shorter.
bool pbl_net__buf_trim(struct pbl_net__buf *b, size_t len);
