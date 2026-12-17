# SPDX-License-Identifier: Apache-2.0
"""Sustained packet SRAM receive fixture. Run L1 with python packet_capture.py <profile>."""
import argparse
import asyncio
from collections import deque
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "sw" / "model"))
from run_proto import Bench, C, ChipModel, ROOT, bench, run_device, weavec  # noqa: E402

PBUF = C.PAGES["pbuf"]
PREG = C.REGS["pbuf"]
OWNER = PBUF + PREG[("owner", "w")][0]
RADDR = PBUF + PREG[("raddr", "w")][0]
RD = PBUF + PREG[("rd", "w")][0]
WORD = PBUF + PREG[("word", "r")][0]
POWN = C.REG_BITS["pbuf_owner"]
TXSTAGE = C.REGS["kit"][("tx_stage", "w")][0]
PROFILES = ("i2s_target", "pdm")


def owner_value(kit, enabled):
    return (kit << POWN["kit_lsb"]) | (int(enabled) << POWN["capture"])


class PdmStream(bench.PdmMicrophone):
    def __init__(self, spec, words, clock_input):
        super().__init__(spec)
        self.bits = deque((word >> i) & 1 for word in words for i in range(31, -1, -1))
        self.bit = self.bits.popleft()
        self.clock_input = clock_input
        self.cycle = 0
        self.rises = []

    def initial(self):
        return {**super().initial(), self.clock_input: 0}

    def step(self, pins):
        self.cycle += 1
        clk = pins[self.clock]
        if clk > self.last_clock:
            self.rises.append(self.cycle)
        return {**super().step(pins), self.clock_input: clk}


class PacketBurst:
    def __init__(self, profile):
        self.comp = weavec.load(ROOT / "protocols" / f"{profile}.yaml")
        test = self.comp.spec["test"]
        self.kit = self.comp.lanes[test["receive"]["lane"]]["kit"]
        self.div = self.comp.params["div"]
        rng = random.Random(0xD25)
        self.words = [rng.getrandbits(32) for _ in range(40)]
        self.tx = []
        if profile == "pdm":
            self.tx = [rng.getrandbits(32) for _ in self.words]
            spec = test["device"]
            self.device = PdmStream(spec, self.words, test["loopback"][spec["clock"]])
        else:
            self.device = bench.I2sTransmitter(test["device"], self.words, self.div)

    async def run(self, write, read, cycles):
        await write(OWNER, owner_value(self.kit, True))
        await cycles(200)
        if self.tx:
            page = C.KIT_PAGES[self.comp.lanes[self.comp.spec["test"]["send"]["lane"]]["kit"]]

            async def put(word):
                b = word.to_bytes(4, "little")
                await write(page + TXSTAGE, b[1:] + b[:1])

            async def wait_for_rises(count):
                for _ in range(200):
                    if self.device.count >= count:
                        return
                    await cycles(8)
                raise AssertionError(f"PDM clock stopped after {self.device.count} of {count} sample edges")

            await put(self.tx[0])
            await put(self.tx[1])
            for i, word in enumerate(self.tx[2:]):
                await wait_for_rises(32 * i + 1)
                await put(word)
            await wait_for_rises(32 * len(self.tx))
            await cycles(100)
            assert self.device.got == self.tx, "PDM transmit words differed"
            rises = self.device.rises
            assert len(rises) == 32 * len(self.tx)
            period = 2 * self.div
            assert all(period // 256 <= b - a <= (period + 255) // 256
                       for a, b in zip(rises, rises[1:])), "PDM clock gap between samples"
        else:
            self.device.start()
            await cycles((32 * len(self.words) + 1) * 2 * self.div // 256 + 100)
            assert not self.device.running, "I2S transmitter did not finish"

        for addr, expected in enumerate(self.words):
            await write(RADDR, addr.to_bytes(PREG[("raddr", "w")][1], "little"))
            await write(RD, 0)
            got = int.from_bytes(await read(WORD, PREG[("word", "r")][1]), "little")
            assert got == expected, f"packet SRAM word {addr}: got {got:#010x}, expected {expected:#010x}"
        return len(self.words)


def model_capture(profile):
    burst = PacketBurst(profile)
    b = Bench(ChipModel())

    def load_image():
        yield from b.cycles(10)
        b.rst_n = 1
        yield from b.cycles(10)
        for step in burst.comp.image:
            if step["op"] == "reset":
                b.rst_n = 0
                yield from b.cycles(2)
                b.rst_n = 1
                yield from b.cycles(2)
            else:
                yield from b.wr(step["addr"], step["data"])

    async def write(addr, data):
        return b.run(b.wr(addr, data))

    async def read(addr, n):
        return b.run(b.rd(addr, n))

    async def cycles(n):
        b.run(b.cycles(n))

    b.run(load_image())
    b.start(run_device(b, burst.comp.pins, burst.device))
    words = asyncio.run(burst.run(write, read, cycles))
    print(f"{profile}: L1 packet SRAM returned {words} words in order, {b.chip.cycles} clocks")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=PROFILES)
    model_capture(parser.parse_args().profile)
