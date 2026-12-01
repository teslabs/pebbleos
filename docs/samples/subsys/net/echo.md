# Networking: Echo

This sample runs an echo service on port 7, over UDP and TCP, IPv4 at
`169.254.77.2` and IPv6 at the link-local address, for a minute, each on a
thread of its own blocking in the socket calls: datagrams are sent back, and
TCP connections, taken one at a time, echo what they receive until the peer
closes. From a host plugged in:

```shell
echo hello | nc -u -w1 169.254.77.2 7
echo hello | nc -w1 169.254.77.2 7
echo hello | nc -6 -w1 fe80::…%en7 7
```

```{pebbleos-sample}
:path: samples/subsys/net/echo
:sources: src/main.c
:output:
```
