# SPDX-License-Identifier: Apache-2.0
"""UART RX with independent transmit and receive bit periods."""

import os
import pathlib
import subprocess
import tempfile

import cocotb
from cocotb.triggers import ClockCycles, ReadOnly, Timer, ValueChange
from cocotb.utils import get_sim_time

from test import C, rd, rd1, start, wr
from test_proto import (KIT_RXPOP, KIT_RXWORD, KIT_STATUS, KIT_TXSTAGE, ROOT, RXF_EMPTY,
                        drive_in, load_image, pin_value, run_proto, weavec)
from uart import pack_tx, unpack_rx


CORE_PS = 16_000


def wire_symbols(value, data_bits, parity, stop_half_bits, *, flip_parity=False, stop=1):
    """Reference waveform as (level, duration in half-bit units)."""
    data = [(value >> i) & 1 for i in range(data_bits)]
    symbols = [(0, 2), *((bit, 2) for bit in data)]
    if parity:
        expected_parity = (sum(data) % 2, 1 - sum(data) % 2, 1, 0)[parity - 1]
        symbols.append((expected_parity ^ flip_parity, 2))
    return [*symbols, (stop, stop_half_bits)]


async def drive_symbols(pins, pin, symbols, period):
    end = previous = 0
    for level, half_bits in symbols:
        drive_in(pins, pin, level)
        end += half_bits * period
        next_edge = (end + 1) // 2
        await Timer((next_edge - previous) * CORE_PS, unit="ps")
        previous = next_edge


async def pop_word(pins, page):
    assert not (await rd1(pins, page + KIT_STATUS)) & RXF_EMPTY, "RX missed a frame"
    value = int.from_bytes(await rd(pins, page + KIT_RXWORD, 4), "little")
    await wr(pins, page + KIT_RXPOP, 0)
    return value


def tx_timing(edges, frames, period, scaled_timer):
    """Check every TX transition and the stop interval of a queued frame pair."""
    cursor = 0
    previous_end = None
    for frame in frames:
        assert cursor < len(edges), "TX missed a frame"
        start_ps, start_level = edges[cursor]
        assert start_level == 0
        if previous_end is not None:
            # Sequencer dispatch may add idle after the hardware stop interval.
            assert 0 <= start_ps - previous_end <= 64 * CORE_PS, "wrong TX stop interval"
        position = 0
        previous_level = 1
        expected = []
        for level, half_bits in frame:
            if level != previous_level:
                offset = (position + 1) // 2 + (scaled_timer and position != 0)
                expected.append((start_ps + offset * CORE_PS, level))
            position += half_bits * period
            previous_level = level
        observed = edges[cursor:cursor + len(expected)]
        assert observed == expected, f"TX transitions {observed}, expected {expected}"
        cursor += len(expected)
        previous_end = start_ps + ((position + 1) // 2 + scaled_timer) * CORE_PS
    assert cursor == len(edges), "unexpected TX transitions"


def check_sigrok(executable, edges, period, data_bits, parity, stop_half_bits, expected):
    """Give the independently captured TX level to the upstream UART decoder."""
    # Rebase the capture to one bit of idle and use the nominated 60 MHz core
    # for time units. Sigrok 0.5.3 exposes stop choices only up to 1.5 bits;
    # tx_timing checks the full stop interval for every format.
    origin = edges[0][0] - period * CORE_PS
    samples = bytearray()
    level = 1
    for timestamp, next_level in edges:
        cycle = round((timestamp - origin) / CORE_PS)
        samples.extend(bytes([level]) * (cycle - len(samples)))
        level = next_level
    samples.extend(bytes([level]) * (4 * period))
    parity_name = ("none", "even", "odd", "one", "zero")[parity]
    decoder = (f"uart:rx=0:baudrate={round(60_000_000 / period)}:data_bits={data_bits}"
               f":parity={parity_name}:stop_bits={min(stop_half_bits, 3) / 2}")
    with tempfile.TemporaryDirectory() as tmp:
        capture = pathlib.Path(tmp) / "tx.bin"
        capture.write_bytes(samples)
        result = subprocess.run([
            executable, "-i", str(capture), "-I", "binary:numchannels=1:samplerate=60000000",
            "-P", decoder, "-A", "uart=rx-data:rx-parity-err:rx-warnings",
        ], check=True, capture_output=True, text=True, timeout=30)
    labels = [line.partition(":")[2].strip() for line in result.stdout.splitlines()]
    assert all(label and all(c in "0123456789abcdefABCDEF" for c in label) for label in labels), result.stdout
    assert [int(label, 16) for label in labels] == list(expected), result.stdout


async def setup_uart(dut, period, data_bits, parity, stop_half_bits, *, force_scale=False):
    recipe = ROOT / "protocols" / "uart.yaml"
    format_params = {
        "period": period, "data_bits": data_bits, "parity": parity, "stop_half_bits": stop_half_bits,
    }
    if force_scale:
        # Exercise the same scale as 300 baud at a shorter period for gate simulation.
        spec = weavec.yaml.safe_load(recipe.read_text(encoding="utf-8"))
        for lane in spec["lanes"].values():
            config = lane["config"]
            config["timer_scale4"] = 1
            config["div"] = f"({config['div']}) / 4"
            config["phase"] = f"(({config['phase']}) + 2) / 4"
        comp = weavec.compile_protocol(spec, format_params)
    else:
        comp = weavec.load(recipe, format_params)
    pins = await start(dut, period_ps=CORE_PS)
    drive_in(pins, comp.pins["RXD"], 1)
    await load_image(pins, comp.image)
    await ClockCycles(dut.clk, 100)
    return pins, comp


async def exercise_uart(dut, period, data_bits, parity, stop_half_bits, tx_values, rx_values, *, force_scale=False):
    pins, comp = await setup_uart(dut, period, data_bits, parity, stop_half_bits, force_scale=force_scale)
    tx_page = C.KIT_PAGES[comp.lanes["tx"]["kit"]]
    rx_page = C.KIT_PAGES[comp.lanes["rx"]["kit"]]
    tx_pin = comp.pins["TXD"]
    rx_pin = comp.pins["RXD"]
    edges = []

    async def capture_tx():
        level = pin_value(dut, tx_pin)
        assert level == 1, "TX should begin idle high"
        while True:
            await ValueChange(dut.uo_out)
            await ReadOnly()
            current = pin_value(dut, tx_pin)
            if current != level:
                edges.append((get_sim_time(unit="ps"), current))
                level = current

    async def drive_rx():
        await Timer(CORE_PS // 4, unit="ps")
        for value in rx_values:
            await drive_symbols(pins, rx_pin, wire_symbols(value, data_bits, parity, stop_half_bits), period)

    cocotb.start_soon(capture_tx())
    receive = cocotb.start_soon(drive_rx())
    for value in tx_values:
        word = pack_tx(value, data_bits, parity, stop_half_bits)
        await wr(pins, tx_page + KIT_TXSTAGE, [(word >> 8) & 255, (word >> 16) & 255, word >> 24, word & 255])
    await receive
    await Timer(2 * period * CORE_PS, unit="ps")

    tx_timing(edges, [wire_symbols(value, data_bits, parity, stop_half_bits) for value in tx_values],
              period, comp.lanes["tx"]["config"]["timer_scale4"])
    if sigrok := os.getenv("UART_SIGROK"):
        check_sigrok(sigrok, edges, period, data_bits, parity, stop_half_bits, tx_values)
    for expected in rx_values:
        word = await pop_word(pins, rx_page)
        assert unpack_rx(word, data_bits, parity) == (expected, False, False), f"wrong RX word {word:#05x}"
    assert (await rd1(pins, rx_page + KIT_STATUS)) & RXF_EMPTY, "unexpected RX word"


@cocotb.test()
@cocotb.parametrize((("data_bits", "parity", "stop_half_bits"),
                     [(5, 0, 3), (6, 1, 4), (7, 2, 2), (8, 3, 3), (9, 4, 4), (9, 2, 3)]))
async def test_uart_frame_formats(dut, data_bits, parity, stop_half_bits):
    # At an odd period, half-bit stop timing exercises the fractional divider.
    # A half bit also exceeds the sequencer dispatch gap, so TX timing can
    # distinguish the configured stop length from the other two choices.
    top = 1 << (data_bits - 1)
    await exercise_uart(dut, 521, data_bits, parity, stop_half_bits,
                        (top | 5, 2), (top | 2, 5))


@cocotb.test()
async def test_uart_extended_timer_path(dut):
    await exercise_uart(dut, 521, 5, 1, 3, (0x15, 2), (0x0E, 5), force_scale=True)


@cocotb.test()
@cocotb.parametrize(rx_period_offset_pct=(-3, 3))
async def test_uart_9bit_at_3_mbaud(dut, rx_period_offset_pct):
    await run_proto(dut, name="uart", overrides={
        "period": 20, "data_bits": 9, "parity": 2, "stop_half_bits": 3,
        "rx_period_offset_pct": rx_period_offset_pct,
    })


@cocotb.test()
async def test_uart_receive_errors(dut):
    period, data_bits, parity, stop_half_bits = 20, 7, 1, 2
    pins, comp = await setup_uart(dut, period, data_bits, parity, stop_half_bits)
    rx_pin = comp.pins["RXD"]
    page = C.KIT_PAGES[comp.lanes["rx"]["kit"]]

    async def transmit(symbols):
        await drive_symbols(pins, rx_pin, symbols, period)
        drive_in(pins, rx_pin, 1)
        await Timer(period * CORE_PS, unit="ps")
        return unpack_rx(await pop_word(pins, page), data_bits, parity)

    assert await transmit(wire_symbols(0x35, data_bits, parity, stop_half_bits,
                                       flip_parity=True)) == (0x35, True, False)
    assert await transmit(wire_symbols(0x26, data_bits, parity, stop_half_bits,
                                       stop=0)) == (0x26, False, True)
    # A sustained low reports one bad frame, then the next falling edge can rearm RX.
    assert await transmit([(0, 48)]) == (0, False, True)
    assert await transmit(wire_symbols(0x4F, data_bits, parity, stop_half_bits)) == (0x4F, False, False)
    assert (await rd1(pins, page + KIT_STATUS)) & RXF_EMPTY, "unexpected RX word during break"


@cocotb.test()
@cocotb.parametrize(period=(8, 12, 20, 521), rx_period_offset_pct=tuple(range(-3, 4)))
async def test_uart_mismatched_clocks(dut, period, rx_period_offset_pct):
    await run_proto(dut, name="uart", overrides={"period": period, "rx_period_offset_pct": rx_period_offset_pct})


@cocotb.test()
@cocotb.parametrize(rx_period_offset_pct=(-3, 3))
async def test_uart_back_to_back(dut, rx_period_offset_pct):
    period = 8
    comp = weavec.load(ROOT / "protocols" / "uart.yaml",
                       {"period": period, "rx_period_offset_pct": rx_period_offset_pct})
    pins = await start(dut)
    receive_pin = comp.pins["RXD"]
    drive_in(pins, receive_pin, 1)
    await load_image(pins, comp.image)
    await ClockCycles(dut.clk, 2 * period)

    page = C.KIT_PAGES[comp.lanes["rx"]["kit"]]
    # Two frames fit in the RX FIFO while the host SPI port is idle.
    for pair in ((0x55, 0xA3), (0x00, 0xFF), (0x0F, 0x80), (0x01, 0xFE)):
        for value in pair:
            frame = (1 << 9) | (value << 1)
            for bit in range(10):
                drive_in(pins, receive_pin, (frame >> bit) & 1)
                await ClockCycles(dut.clk, period)

        for value in pair:
            assert not (await rd1(pins, page + KIT_STATUS)) & RXF_EMPTY, f"RX missed {value:#04x}"
            received = int.from_bytes(await rd(pins, page + KIT_RXWORD, 4), "little")
            assert received == 0x100 | value, f"RX word {received:#05x} for {value:#04x}"
            await wr(pins, page + KIT_RXPOP, 0)
        assert (await rd1(pins, page + KIT_STATUS)) & RXF_EMPTY, "RX produced an extra word"
