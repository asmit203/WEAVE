# SPDX-License-Identifier: Apache-2.0
"""Whole-chip cycle model from the pins: src/project.v wiring of the block models
(seq, 4 kits, line-coder pool, extras pool, router, top glue). One call to step()
is one rising clock edge. Outputs (uo_out, uio_out, uio_oe) are flop outputs, so
they are read from the state before or after a step, as a bench would.

Sequencer readback models the IRQ code used by fault campaigns. Other seq page
reads return 0."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "isa"))
import weave_cfg as C  # noqa: E402
from kit_model import KitModel  # noqa: E402
from pool_model import PoolModel  # noqa: E402
from seq_model import SeqModel  # noqa: E402
from top_model import PG, TopModel  # noqa: E402
from xpool_model import RouterModel, XPoolModel  # noqa: E402

K, T = 4, 6
SEQ_IRQC = C.REGS["seq"][("irqc", "r")][0]


def pack(vals, w):
    return sum(v << (w * g) for g, v in enumerate(vals))


class ChipModel:
    def __init__(self):
        self.seq = SeqModel(T=T, K=K)
        self.kits = [KitModel(kid=g) for g in range(K)]
        self.pool, self.xpool, self.rt, self.top = PoolModel(), XPoolModel(), RouterModel(), TopModel()
        self.srd = 0
        self.cycles = 0

    # pins (flop outputs)
    @property
    def uo_out(self):
        return self.top.outputs(self._top_in())["uo_out"]

    @property
    def uio_out(self):
        return self.rt.uio_out

    @property
    def uio_oe(self):
        return self.rt.uio_oe

    def _kit_out(self):
        """Kit outputs; pool/xpool returns depend only on kit state (to_pool, to_x)."""
        lane_in = [(self.rt.lane_in >> (4 * g)) & 0xF for g in range(K)]
        pre = [km.outputs({"lane_in": lane_in[g], "pool_in": 0, "x_in": 0}) for g, km in enumerate(self.kits)]
        p_ret = self.pool.outputs(pack([o["to_pool"] for o in pre], 32))["to_kits"]
        x_ret = self.xpool.outputs(pack([o["to_x"] for o in pre], 8))["to_kits"]
        peers = [km.f("sync_peer") for km in self.kits]
        room = [(km.rxf.empty << 3) | (km.rxf.full << 2) for km in self.kits]
        links = [km.sync_link(room[peer]) for km, peer in zip(self.kits, peers)]
        sync_in = [links[peer] for peer in peers]
        ko = [km.outputs({"lane_in": lane_in[g], "pool_in": (p_ret >> (32 * g)) & 0xFFFFFFFF,
                          "x_in": (x_ret >> (8 * g)) & 0xFF, "sync_in": sync_in[g]}) for g, km in enumerate(self.kits)]
        return ko, lane_in, p_ret, x_ret, sync_in

    def _top_in(self, ko=None, ui_in=0, rst_n=1):
        if ko is None:
            ko = self._kit_out()[0]
        return {"rst_n": rst_n, "ui_in": ui_in, "srd": self.srd, "prd": self.pool.rdata, "xrd": self.xpool.rdata,
                "krd": pack([o["rdata"] for o in ko], 8), "kpush": pack([o["rx_push"] for o in ko], 1),
                "kmb": pack([o["mov_b"] for o in ko], 32), "kirq": pack([o["irq"] for o in ko], 1),
                "sirq": self.seq.irq, "r_uo": self.rt.uo}

    def step(self, ui_in, uio_in, rst_n=1):
        s, tm, hb = self.seq, self.top, self.top.hb
        ko, lane_in, p_ret, x_ret, sync_in = self._kit_out()
        rb = tm.r_top                                   # r_seq = r_pool = r_x = r_kit = r_top
        a, wd, wr = hb.bus_addr, hb.bus_wdata, hb.bus_wr
        so = {o: getattr(s, o) for o in SeqModel.OUTS}  # seq flop outputs before the edge
        if so["cfg_wr"]:                                # sequencer CFG writes share the block ports
            t = so["cfg_tgt"]
            spage = (PG["kit"] + so["act_kit"] if t == 0 else PG["pool"] if t == 1 else
                     PG["xpool"] if t == 2 else PG["router"])
            kwr, ka, kwd = 1, spage << 8 | so["cfg_waddr"], so["cfg_wdata"]
        else:
            kwr, ka, kwd = wr, a, wd
        kpage = ka >> 8
        ti = self._top_in(ko, ui_in, rst_n)
        self.srd = s.irqc if a & 0x3F == SEQ_IRQC else 0

        s.step(rb, wr=int(wr and a >> 8 == PG["seq"]), waddr=a & 0x3F, wdata=wd,
               kit_flags=pack([o["flags"] for o in ko], 24), kit_rx=pack([o["mov_a"] for o in ko], 32),
               kit_sh=pack([o["mov_b"] for o in ko], 32), kit_st=pack([o["mov_c"] for o in ko], 32))
        for g, km in enumerate(self.kits):
            km.step(rst_n=rb, wr=int(kwr and kpage == PG["kit"] + g), waddr=ka & 0x1F, wdata=kwd,
                    raddr=a & 0x1F, act_in=so["act"], act_kit=so["act_kit"], mov_data=so["mov_data"],
                    mov_we=so["mov_we"], mov_pop=so["mov_pop"], mov_port=so["mov_port"],
                    pin_we=so["pin_we"], pin_val=so["pin_val"], bank_we=so["bank_we"],
                    bank_val=so["bank_val"], flag_clr=so["flag_clr"], flag_idx=so["flag_idx"],
                    lane_in=lane_in[g], pool_in=(p_ret >> (32 * g)) & 0xFFFFFFFF,
                    x_in=(x_ret >> (8 * g)) & 0xFF, sync_in=sync_in[g])
        self.pool.step(rst_n=rb, wr=int(kwr and kpage == PG["pool"]), waddr=ka & 0x7F, wdata=kwd,
                       raddr=a & 0x7F, from_kits=pack([o["to_pool"] for o in ko], 32))
        self.xpool.step(rst_n=rb, wr=int(kwr and kpage == PG["xpool"]), waddr=ka & 0x1F, wdata=kwd,
                        raddr=a & 0x1F, from_kits=pack([o["to_x"] for o in ko], 8))
        self.rt.step(rst_n=rb, out_en=tm.gctl & 1, lane_out=pack([o["lane_out"] for o in ko], 4),
                     lane_oe=pack([o["lane_oe"] for o in ko], 4), ui=ui_in & 0x1F, uio_in=uio_in)
        self.rt.write(int(kwr and kpage == PG["router"]), ka & 0x1F, kwd)
        tm.step(**ti)
        self.cycles += 1
