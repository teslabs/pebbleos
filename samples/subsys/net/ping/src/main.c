/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <stdio.h>

#include <pbl/kernel/delay.h>
#include <pbl/net/net.h>
#include <pbl/util/byteorder.h>

#define UP_MS        60000U
#define IPV6_WAIT_MS 10000U
#define POLL_MS      500U
#define MAX_ADDRS    4U

// A link-local address, which a host plugged in directly also takes when no DHCP server answers
static const struct pbl_net_ipv4_config s_cfg = {
  .addr = {{169, 254, 77, 2}},
  .prefix_len = 16,
};

static void prv_print_ipv6(const struct pbl_net_ipv6_addr *a) {
  printf("net: ");
  for (size_t i = 0U; i < sizeof(a->b); i += 2U) {
    printf("%s%x", i == 0U ? "" : ":", pbl_get_be16(&a->b[i]));
  }
  printf("\n");
}

int main(void) {
  struct pbl_net_ipv6_addr addrs[MAX_ADDRS];
  uint32_t waited = 0U;
  size_t n;
  int ret;

  ret = pbl_net_init();
  if (ret != 0) {
    fprintf(stderr, "net: init failed (%d)\n", ret);
    return ret;
  }

  ret = pbl_net_set_ipv4(&s_cfg);
  if (ret != 0) {
    fprintf(stderr, "net: address failed (%d)\n", ret);
    return ret;
  }

  printf("net: %u.%u.%u.%u/%u\n", s_cfg.addr.b[0], s_cfg.addr.b[1], s_cfg.addr.b[2],
         s_cfg.addr.b[3], s_cfg.prefix_len);

  // The link-local address comes once the link is up and the address checked
  while ((n = pbl_net_get_ipv6(addrs, MAX_ADDRS)) == 0U && waited < IPV6_WAIT_MS) {
    pbl_sleep_ms(POLL_MS);
    waited += POLL_MS;
  }

  for (size_t i = 0U; i < n; i++) {
    prv_print_ipv6(&addrs[i]);
  }

  pbl_sleep_ms(UP_MS - waited);

  printf("Sample done\n");

  return 0;
}
