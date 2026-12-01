/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <pbl/drivers/net/ethernet.h>
#include <pbl/kernel/delay.h>
#include <pbl/kernel/sem.h>
#include <pbl/kernel/time.h>
#include <pbl/util/byteorder.h>

#define LINK_TIMEOUT_MS 10000U
#define RX_PERIOD_MS    10000U
#define NUM_FRAMES      5
#define SEND_PERIOD_MS  1000U

// The local experimental EtherType
#define ETHERTYPE 0x88B5U

static PBL_SEM_DEFINE(s_rx, 0, 1);
static PBL_SEM_DEFINE(s_link, 0, 1);

static void prv_rx_ready(const struct pbl_eth *eth, void *arg) {
  pbl_sem_give(&s_rx);
}

static void prv_link_changed(const struct pbl_eth *eth, bool up, void *arg) {
  printf("ethernet: link %s\n", up ? "up" : "down");
  if (up) {
    pbl_sem_give(&s_link);
  }
}

static const struct pbl_eth_callbacks s_callbacks = {
  .rx_ready = prv_rx_ready,
  .link_changed = prv_link_changed,
};

#define PAYLOAD_LEN 46U
#define FRAME_LEN   (PBL_ETH_HDR_LEN + PAYLOAD_LEN)

static const uint8_t s_broadcast[PBL_ETH_ADDR_LEN] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static void prv_payload(char payload[PAYLOAD_LEN], int seq) {
  memset(payload, 0, PAYLOAD_LEN);
  snprintf(payload, PAYLOAD_LEN, "pebbleos ethernet sample %d", seq);
}

// Gathered from its pieces into the controller's buffer
static int prv_send_copy(const uint8_t addr[PBL_ETH_ADDR_LEN], int seq) {
  const pbl_be16_t type = pbl_be16_make(ETHERTYPE);
  char payload[PAYLOAD_LEN];
  const struct pbl_eth_buf bufs[] = {
    {s_broadcast, sizeof(s_broadcast)},
    {addr, PBL_ETH_ADDR_LEN},
    {&type, sizeof(type)},
    {payload, sizeof(payload)},
  };

  prv_payload(payload, seq);

  return pbl_eth_send(ETHERNET, bufs, sizeof(bufs) / sizeof(bufs[0]), 0U);
}

// Built in place in a buffer the controller lends
static int prv_send_lent(const uint8_t addr[PBL_ETH_ADDR_LEN], int seq) {
  struct pbl_eth_tx_loan loan;
  int ret;

  ret = pbl_eth_send_loan(ETHERNET, &loan);
  if (ret != 0) {
    return ret;
  }

  memcpy(&loan.data[0], s_broadcast, PBL_ETH_ADDR_LEN);
  memcpy(&loan.data[PBL_ETH_ADDR_LEN], addr, PBL_ETH_ADDR_LEN);
  pbl_put_be16(ETHERTYPE, &loan.data[2U * PBL_ETH_ADDR_LEN]);
  prv_payload((char *)&loan.data[PBL_ETH_HDR_LEN], seq);

  return pbl_eth_send_commit(ETHERNET, &loan, 0U, FRAME_LEN, 0U);
}

static int prv_send(const uint8_t addr[PBL_ETH_ADDR_LEN], int seq, bool lent) {
  for (int tries = 0; tries < 100; tries++) {
    int ret = lent ? prv_send_lent(addr, seq) : prv_send_copy(addr, seq);
    if (ret != -ENOBUFS) {
      return ret;
    }
    pbl_sleep_ms(1U);
  }

  return -ENOBUFS;
}

// The length of the next received frame, read in place when the controller lends it
static int prv_recv(uint8_t *frame, size_t size, bool lent) {
  struct pbl_eth_rx_loan loan;
  int ret;

  if (!lent) {
    return pbl_eth_recv(ETHERNET, frame, size);
  }

  ret = pbl_eth_recv_loan(ETHERNET, &loan);
  if (ret != 0) {
    return ret;
  }

  ret = (int)loan.len;
  pbl_eth_recv_return(ETHERNET, &loan);

  return ret;
}

int main(void) {
  static uint8_t frame[PBL_ETH_FRAME_MAX];
  const uint32_t caps = pbl_eth_get_caps(ETHERNET);
  const bool tx_lent = (caps & PBL_ETH_CAP_TX_LOAN) != 0U;
  const bool rx_lent = (caps & PBL_ETH_CAP_RX_LOAN) != 0U;
  uint8_t addr[PBL_ETH_ADDR_LEN];
  uint32_t frames = 0U, bytes = 0U;
  uint64_t start, end;
  int sent = 0;
  int ret;

  pbl_eth_get_addr(ETHERNET, addr);
  printf("ethernet: address %02x:%02x:%02x:%02x:%02x:%02x\n", addr[0], addr[1], addr[2], addr[3],
         addr[4], addr[5]);

  printf("ethernet: sending %s, receiving %s\n", tx_lent ? "in place" : "by copy",
         rx_lent ? "in place" : "by copy");

  pbl_eth_set_callbacks(ETHERNET, &s_callbacks, nullptr);

  ret = pbl_eth_start(ETHERNET);
  if (ret != 0) {
    fprintf(stderr, "ethernet: start failed (%d)\n", ret);
    return ret;
  }

  if (pbl_sem_take(&s_link, PBL_MSEC(LINK_TIMEOUT_MS)) != 0) {
    fprintf(stderr, "ethernet: no link\n");
    (void)pbl_eth_stop(ETHERNET);
    return -ENETDOWN;
  }

  // One frame a second from a second after the link comes up, as the other end may take a moment
  // to receive
  start = pbl_uptime_ms();
  end = start + RX_PERIOD_MS;
  while (pbl_uptime_ms() < end) {
    if (sent < NUM_FRAMES && pbl_uptime_ms() >= start + (uint64_t)(sent + 1) * SEND_PERIOD_MS) {
      ret = prv_send(addr, sent, tx_lent);
      if (ret != 0) {
        fprintf(stderr, "ethernet: send failed (%d)\n", ret);
        (void)pbl_eth_stop(ETHERNET);
        return ret;
      }
      sent++;
    }

    while ((ret = prv_recv(frame, sizeof(frame), rx_lent)) >= 0) {
      frames++;
      bytes += (uint32_t)ret;
    }
    if (ret != -EAGAIN) {
      fprintf(stderr, "ethernet: receive failed (%d)\n", ret);
    }
    (void)pbl_sem_take(&s_rx, PBL_MSEC(100U));
  }

  printf("ethernet: sent %d frames\n", sent);
  printf("ethernet: received %lu frames, %lu bytes, in %u s\n", (unsigned long)frames,
         (unsigned long)bytes, RX_PERIOD_MS / 1000U);

  ret = pbl_eth_stop(ETHERNET);
  if (ret != 0) {
    fprintf(stderr, "ethernet: stop failed (%d)\n", ret);
    return ret;
  }

  printf("Sample done\n");

  return 0;
}
