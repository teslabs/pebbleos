# Networking: Ping

This sample starts the network stack on the board's Ethernet controller with
a link-local IPv4 address, `169.254.77.2/16`, which a host plugged in directly
also takes when no DHCP server answers, and prints the IPv6 link-local address
the stack configures once the link is up. For a minute it answers `ping` and
`ping6` from the host.

```{pebbleos-sample}
:path: samples/subsys/net/ping
:sources: src/main.c
:output:
```
