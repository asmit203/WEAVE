"""
LibreLane plugin: extend the tile's Metal4 power stripes over the IHP SRAM
macro (see odb_stripes.py for what the step does and why).

Based on Ken Pettit's librelane_plugin_prism_pdn.py from
https://github.com/kdp1965/ihp-um-janestreet-prism.

LibreLane loads this file automatically, as it imports any librelane_plugin_*
module from the directory it runs in (the repository root). The "meta" block
in src/config.json selects the project steps.
"""
import os
import re
from decimal import Decimal
from pathlib import Path

from librelane.common import Path as ViewPath
from librelane.config import Variable
from librelane.logging import info
from librelane.state import DesignFormat
from librelane.steps import Step, StepError
from librelane.steps.odb import OdbpyStep

HERE = os.path.dirname(os.path.abspath(__file__))


@Step.factory.register()
class ExtendPowerStripes(OdbpyStep):
    id = "Project.ExtendPowerStripes"
    name = "Extend Power Stripes Over the IHP SRAM"

    config_vars = [
        Variable("EXTEND_STRIPES_LAYER", str, "The tile's vertical single-layer PDN layer, which is also the layer of the IHP SRAM's power columns.", default="Metal4"),
        Variable("EXTEND_STRIPES_CLEARANCE", Decimal, "Spacing kept between a drawn stripe and the tile's signal pins on the stripe layer.", units="µm", default=Decimal("0.24")),
        Variable("EXTEND_STRIPES_PIN_FACE_MARGIN", Decimal, "No rail via stack within this distance of a macro edge that carries pins (the stack would block the pins' escape); 0 leaves pdngen's stacks alone.", units="µm", default=Decimal("3")),
        Variable("EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER", bool, "In each bit-cell array of an IHP SRAM, add a VPWR/VGND stripe pair on every other available pair position (the grid's pairs stay; the macro's standard-cell band is left as the grid gives it).", default=False),
    ]

    def get_script_path(self):
        return os.path.join(HERE, "odb_stripes.py")

    def get_command(self):
        cmd = super().get_command() + [
            "--layer", self.config["EXTEND_STRIPES_LAYER"],
            "--clearance", str(self.config["EXTEND_STRIPES_CLEARANCE"]),
            "--pin-face-margin", str(self.config["EXTEND_STRIPES_PIN_FACE_MARGIN"]),
        ]
        if self.config["EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER"]:
            cmd += ["--sram-array-every-other"]
        return cmd


@Step.factory.register()
class Metal4Signature(Step):
    id = "Project.Metal4Signature"
    name = "Add the WEAVE Metal4 Signature"
    stream_views = [DesignFormat.GDS, DesignFormat.MAG_GDS, DesignFormat.KLAYOUT_GDS]
    inputs = outputs = [*stream_views, DesignFormat.LEF]

    def run(self, state_in, **kwargs):
        import klayout.db as kdb

        data = Path(HERE, "metal4_signature.txt").read_text(encoding="utf-8")
        rectangles = [line.split() for line in data.splitlines() if line and not line.startswith("#")]
        if not rectangles or self.config["PDK"] != "ihp-sg13cmos5l":
            raise StepError("The signature requires nonempty artwork and the IHP SG13CMOS5L PDK.")

        design = self.config["DESIGN_NAME"]
        views = {}
        for view in self.stream_views:
            layout = kdb.Layout()
            layout.read(str(state_in[view]))
            top = layout.top_cell()
            if top is None or top.name != design:
                raise StepError(f"Expected {design} as the sole top cell of {view.id}.")

            dbu = Decimal(str(layout.dbu))

            def grid(value):
                units = Decimal(value) / dbu
                if units != units.to_integral_value():
                    raise StepError(f"Coordinate {value} is off the {view.id} grid ({dbu} µm).")
                return int(units)

            art = kdb.Region()
            for x1, y1, x2, y2 in (tuple(map(grid, rect)) for rect in rectangles):
                if x1 >= x2 or y1 >= y2:
                    raise StepError("The signature contains an invalid rectangle.")
                art.insert(kdb.Box(x1, y1, x2, y2))
            art.merge()
            die = kdb.Box(*map(grid, self.config["DIE_AREA"]))
            if not (art - kdb.Region(die)).is_empty():
                raise StepError(f"Metal4 signature extends outside the die in {view.id}.")

            # Use the placed SRAM extents, including the transform of each instance.
            macros = self.config["MACROS"]
            found = set()
            for inst in top.each_inst():
                if inst.cell.name in macros:
                    found.add(inst.cell.name)
                    if not art.interacting(kdb.Region(inst.bbox())).is_empty():
                        raise StepError(f"Metal4 signature touches {inst.cell.name} in {view.id}.")
            if found != macros.keys():
                raise StepError(f"Could not locate every placed macro in {view.id}.")

            # Square expansion conservatively includes diagonal clearance and rejects
            # even boundary contact at 0.5 µm. Include Metal4 pin geometry as well.
            clearance = art.sized(grid("0.5"))
            for layer in layout.layer_indices():
                if layout.get_info(layer).layer == 50:
                    existing = kdb.Region(top.begin_shapes_rec_touching(layer, clearance.bbox()))
                    if not clearance.interacting(existing).is_empty():
                        raise StepError(f"Signature overlaps or is within 0.5 µm of Metal4 in {view.id}.")

            top.shapes(layout.layer(50, 0)).insert(art)
            options = kdb.SaveLayoutOptions()
            options.gds2_write_timestamps = False
            output = Path(self.step_dir, f"{design}.{view.extension}")
            layout.write(str(output), options)
            views[view] = ViewPath(str(output))

        # Magic writes the frozen DEF-based abstract. Add just the signature as
        # Metal4 blockages, preserving its pin geometry and existing obstructions.
        lef = Path(state_in[DesignFormat.LEF]).read_text(encoding="utf-8")
        obs = re.search(r"(?ms)^  OBS[ \t]*\n(.*?)^  END[ \t]*$", lef)
        metal4 = obs and re.search(r"(?m)^[ \t]+LAYER Metal4[ \t]+;[ \t]*\n", obs[1])
        if not metal4:
            raise StepError("Could not locate Metal4 macro obstructions in the generated LEF.")
        start = obs.start(1) + metal4.end()
        blockages = "".join(f"        RECT {' '.join(rect)} ;\n" for rect in rectangles)
        output = Path(self.step_dir, f"{design}.lef")
        output.write_text(lef[:start] + blockages + lef[start:], encoding="utf-8")
        views[DesignFormat.LEF] = ViewPath(str(output))
        info(f"Added {art.count()} Metal4 polygons to the GDS views and {len(rectangles)} LEF obstructions.")
        return views, {}
