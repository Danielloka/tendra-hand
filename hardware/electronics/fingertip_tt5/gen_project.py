"""Write tt5_flex.kicad_pro (design rules + net classes live here in KiCad 10) and the library tables.

Run with any Python 3 (no KiCad modules needed); make.sh runs it first.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import tt5_geometry as G  # noqa: E402
import tt5_layout as L  # noqa: E402


def netclass(name, clearance, width, pattern=None):
    return {
        "name": name,
        "clearance": clearance,
        "track_width": width,
        "via_diameter": L.VIA_D,
        "via_drill": L.VIA_DRILL,
        "microvia_diameter": 0.3,
        "microvia_drill": 0.1,
        "diff_pair_gap": 0.1,
        "diff_pair_via_gap": 0.25,
        "diff_pair_width": 0.1,
        "line_style": 0,
        "pcb_color": "rgba(0, 0, 0, 0.000)",
        "schematic_color": "rgba(0, 0, 0, 0.000)",
        "wire_width": 6,
        "bus_width": 12,
        "priority": 2147483647 if name == "Default" else 0,
    }


def project() -> dict:
    rules = {
        "min_clearance": L.CLEARANCE,
        "min_connection": 0.0,
        "min_copper_edge_clearance": G.COPPER_EDGE,
        "min_hole_clearance": 0.20,
        "min_hole_to_hole": 0.25,
        "min_microvia_diameter": 0.2,
        "min_microvia_drill": 0.1,
        "min_resolved_spokes": 1,
        "min_silk_clearance": 0.0,
        "min_text_height": 0.8,
        "min_text_thickness": 0.08,
        "min_through_hole_diameter": L.VIA_DRILL,
        "min_track_width": L.TRACK_MIN,
        "min_via_annular_width": 0.125,
        "min_via_diameter": L.VIA_D,
        "solder_mask_to_copper_clearance": 0.0,
        "use_height_for_length_calcs": True,
    }
    return {
        "board": {
            "design_settings": {
                "defaults": {},
                "diff_pair_dimensions": [],
                "drc_exclusions": [],
                "meta": {"version": 2},
                "rule_severities": {},
                "rules": rules,
                "track_widths": [0.0, L.W_SIG, L.W_PWR, 0.25],
                "via_dimensions": [{"diameter": 0.0, "drill": 0.0}, {"diameter": L.VIA_D, "drill": L.VIA_DRILL}],
                "zones_allow_external_fillets": False,
            },
            "layer_presets": [],
            "viewports": [],
        },
        "boards": [],
        "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
        "meta": {"filename": "tt5_flex.kicad_pro", "version": 3},
        "net_settings": {
            "classes": [netclass("Default", L.CLEARANCE, L.W_SIG)],
            "meta": {"version": 4},
            "net_colors": None,
            "netclass_assignments": None,
            "netclass_patterns": [],
        },
        "pcbnew": {"last_paths": {}, "page_layout_descr_file": ""},
        "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
        "sheets": [],
        "text_variables": {},
    }


def write() -> None:
    (HERE / "tt5_flex.kicad_pro").write_text(json.dumps(project(), indent=2) + "\n", encoding="utf8")
    # project tables: tt5 + the stock libraries this design uses (so ERC/DRC work even without
    # KiCad's global tables, e.g. on a fresh install or in CI)
    sym = [
        ("tt5", "${KIPRJMOD}/lib/tt5.kicad_sym", "Tendra TT5 fingertip parts"),
        ("Device", "${KICAD10_SYMBOL_DIR}/Device.kicad_sym", "KiCad stock"),
        ("power", "${KICAD10_SYMBOL_DIR}/power.kicad_sym", "KiCad stock"),
        ("Connector_Generic", "${KICAD10_SYMBOL_DIR}/Connector_Generic.kicad_sym", "KiCad stock"),
    ]
    fp = [
        ("tt5", "${KIPRJMOD}/lib/tt5.pretty", "Tendra TT5 fingertip footprints"),
    ]

    def table(kind, rows):
        body = "".join(
            f'  (lib (name "{n}")(type "KiCad")(uri "{u}")(options "")(descr "{d}"))\n'
            for n, u, d in rows
        )
        return f"({kind}\n  (version 7)\n{body})\n"

    (HERE / "sym-lib-table").write_text(table("sym_lib_table", sym), encoding="utf8")
    (HERE / "fp-lib-table").write_text(table("fp_lib_table", fp), encoding="utf8")


if __name__ == "__main__":
    write()
    print("wrote tt5_flex.kicad_pro, sym-lib-table, fp-lib-table")
