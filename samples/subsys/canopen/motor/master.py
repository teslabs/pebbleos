#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

"""CANopen master for the motor drive sample.

Resets the drive and starts it, has it identify its motor, then runs the motor
in profile velocity, profile position, cyclic synchronous velocity, position and
torque modes, quick stops it and switches it off. Exits with an error at the
first step that does not do what it should.
"""

import argparse
import sys
import time

import canopen

NODE_ID = 6

SW_STATE = 0x6F
SW_SWITCH_ON_DISABLED = 0x40
SW_OPERATION_ENABLED = 0x27
SW_TARGET_REACHED = 1 << 10
SW_SETPOINT_ACK = 1 << 12

CW_SHUTDOWN = 0x06
CW_FAULT_RESET = 0x80
CW_ENABLE = 0x0F
CW_QUICK_STOP = 0x0B
CW_NEW_SETPOINT = 1 << 4

MODE_PP = 1
MODE_PV = 3
MODE_CSP = 8
MODE_CSV = 9
MODE_CST = 10

IDENTIFY_RUNNING = 1
IDENTIFY_DONE = 2

# Counts of a turn, known once the drive identified its motor: the encoder's, or six a pole
# pair with Hall sensors alone
turn = 0


def counts(turns):
    return round(turns * turn)


def velocity_margin():
    return max(counts(0.05), 16)


def position_margin():
    return max(counts(0.0025), 2)


def fail(message):
    sys.exit(f"FAIL: {message}")


def wait_status(node, mask, value, timeout=2):
    end = time.monotonic() + timeout
    sw = 0
    while time.monotonic() < end:
        sw = node.sdo["statusword"].raw
        if sw & mask == value:
            return sw
        time.sleep(0.02)
    fail(f"statusword 0x{sw:04x}, expected 0x{value:04x} in 0x{mask:04x}")


def enable(node, mode):
    node.sdo["modes_of_operation"].raw = mode
    node.sdo["controlword"].raw = CW_SHUTDOWN
    node.sdo["controlword"].raw = CW_ENABLE
    wait_status(node, SW_STATE, SW_OPERATION_ENABLED)


def set_mode(node, mode):
    node.sdo["modes_of_operation"].raw = mode
    shown = node.sdo["modes_of_operation_display"].raw
    if shown != mode:
        fail(f"mode {shown}, expected {mode}")


def check(name, actual, expected, margin):
    print(f"{name}: {actual}, expected {expected}")
    if abs(actual - expected) > margin:
        fail(f"{name} off by {actual - expected}")


def identify(node):
    global turn
    node.sdo["identify"].raw = IDENTIFY_RUNNING
    end = time.monotonic() + 30
    while node.sdo["identify"].raw == IDENTIFY_RUNNING:
        if time.monotonic() > end:
            fail("identification did not end")
        time.sleep(0.1)
    if node.sdo["identify"].raw != IDENTIFY_DONE:
        fail("identification failed")
    for name in (
        "pole_pairs",
        "encoder_counts",
        "resistance",
        "inductance",
        "flux_linkage",
        "inertia",
        "friction",
    ):
        print(f"{name}: {node.sdo[name].raw:.6g}")
    encoder = node.sdo["encoder_counts"].raw
    turn = abs(encoder) if encoder != 0 else 6 * node.sdo["pole_pairs"].raw


def profile_velocity(node):
    set_mode(node, MODE_PV)
    node.sdo["target_velocity"].raw = counts(4)
    wait_status(node, SW_TARGET_REACHED, SW_TARGET_REACHED, timeout=3)
    time.sleep(0.5)
    check(
        "profile velocity",
        node.sdo["velocity_actual_value"].raw,
        counts(4),
        velocity_margin(),
    )


def profile_position(node):
    set_mode(node, MODE_PP)
    target = node.sdo["position_actual_value"].raw + counts(2)
    node.sdo["target_position"].raw = target
    node.sdo["controlword"].raw = CW_ENABLE | CW_NEW_SETPOINT
    wait_status(node, SW_SETPOINT_ACK, SW_SETPOINT_ACK)
    node.sdo["controlword"].raw = CW_ENABLE
    wait_status(node, SW_TARGET_REACHED, SW_TARGET_REACHED, timeout=5)
    check(
        "profile position",
        node.sdo["position_actual_value"].raw,
        target,
        position_margin(),
    )


def cyclic_velocity(node, period):
    set_mode(node, MODE_CSV)
    node.rpdo[3]["target_velocity"].raw = counts(-4)
    node.rpdo[3].start(period)
    time.sleep(1.5)
    node.tpdo[3].wait_for_reception(1)
    check(
        "cyclic velocity",
        node.tpdo[3]["velocity_actual_value"].raw,
        counts(-4),
        velocity_margin(),
    )
    node.rpdo[3].stop()


def cyclic_position(node, period):
    start = node.sdo["position_actual_value"].raw
    node.rpdo[2]["target_position"].raw = start
    node.rpdo[2].start(period)
    set_mode(node, MODE_CSP)
    # A ramp of half a turn in a second, a step every period
    steps = int(1 / period)
    for n in range(1, steps + 1):
        node.rpdo[2]["target_position"].raw = start + n * counts(0.5) // steps
        node.rpdo[2].update()
        time.sleep(period)
    time.sleep(1)
    node.tpdo[2].wait_for_reception(1)
    check(
        "cyclic position",
        node.tpdo[2]["position_actual_value"].raw,
        start + counts(0.5),
        position_margin(),
    )
    node.rpdo[2].stop()


def cyclic_torque(node, period):
    node.rpdo[4]["target_torque"].raw = 0
    node.rpdo[4].start(period)
    set_mode(node, MODE_CST)
    before = node.sdo["velocity_actual_value"].raw
    # Briefly, before the speed it gives takes the voltage the current needs, but past a SYNC
    # to apply it, the average of the actual torque and a SYNC to send it
    node.rpdo[4]["target_torque"].raw = 150
    node.rpdo[4].update()
    time.sleep(0.25)
    node.tpdo[3].wait_for_reception(1)
    torque = node.tpdo[3]["torque_actual_value"].raw
    after = node.tpdo[3]["velocity_actual_value"].raw
    node.rpdo[4]["target_torque"].raw = 0
    node.rpdo[4].update()
    check("cyclic torque", torque, 150, 40)
    print(f"cyclic torque: velocity {before} to {after}")
    if after <= before:
        fail("torque did not speed the motor up")
    node.rpdo[4].stop()


def quick_stop(node):
    set_mode(node, MODE_PV)
    node.sdo["target_velocity"].raw = counts(4)
    wait_status(node, SW_TARGET_REACHED, SW_TARGET_REACHED, timeout=5)
    node.sdo["controlword"].raw = CW_QUICK_STOP
    wait_status(node, SW_STATE, SW_SWITCH_ON_DISABLED, timeout=3)
    check("quick stop", node.sdo["velocity_actual_value"].raw, 0, velocity_margin())


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--interface", required=True, help="python-can interface")
    parser.add_argument("--channel", required=True, help="python-can channel")
    parser.add_argument("--bitrate", type=int, default=500000)
    parser.add_argument(
        "--baudrate", type=int, help="console baud rate, for the pbl-console interface"
    )
    parser.add_argument("--eds", required=True, help="od.eds from the build directory")
    parser.add_argument("--sync", type=float, default=100, help="SYNC rate in Hz")
    args = parser.parse_args()
    period = 1 / args.sync

    network = canopen.Network()
    console = {} if args.baudrate is None else {"baudrate": args.baudrate}
    network.connect(
        interface=args.interface, channel=args.channel, bitrate=args.bitrate, **console
    )
    node = canopen.RemoteNode(NODE_ID, args.eds)
    network.add_node(node)

    try:
        node.nmt.state = "RESET"
        node.nmt.wait_for_bootup(5)
        node.tpdo.read()
        node.rpdo.read()
        node.nmt.state = "OPERATIONAL"
        # A fault of an earlier run outlasts the reset of the communication
        node.sdo["controlword"].raw = 0
        node.sdo["controlword"].raw = CW_FAULT_RESET
        wait_status(node, SW_STATE, SW_SWITCH_ON_DISABLED)

        identify(node)

        node.sdo["velocity_limit"].raw = float(counts(10))
        node.sdo["profile_velocity"].raw = counts(8)
        node.sdo["profile_acceleration"].raw = counts(12)
        node.sdo["quick_stop_deceleration"].raw = counts(24)
        network.sync.start(period)

        enable(node, MODE_PV)
        profile_velocity(node)
        profile_position(node)
        cyclic_velocity(node, period)
        cyclic_position(node, period)
        cyclic_torque(node, period)
        quick_stop(node)

        node.sdo["controlword"].raw = CW_SHUTDOWN
        network.sync.stop()
        node.nmt.state = "PRE-OPERATIONAL"
        print("done")
    finally:
        network.disconnect()


if __name__ == "__main__":
    main()
