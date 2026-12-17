# SPDX-License-Identifier: Apache-2.0
"""Cocotb cases for the campaign runner, with a fresh bench per control and fault."""
import json
import os

import cocotb

from test_proto import run_proto


def register(profile, index, control):
    async def exercise(dut):
        await run_proto(dut, fault=profile, control=control)

    name = f"{'control' if control else 'fault'}_{index}"
    globals()[name] = cocotb.test(name=name)(exercise)


for index, profile in enumerate(json.loads(os.environ.get("PROTO_FAULT_PROFILES", "[]"))):
    register(profile, index, control=True)
    register(profile, index, control=False)
