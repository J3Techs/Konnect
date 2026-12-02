//! Static registry mapping toolset names → ToolDef slices.
//!
//! Each toolset module exposes a `tools()` function returning its Vec<ToolDef>.
//! This registry wires them together by name.

use super::ToolsetMeta;
use crate::tools::ToolDef;
use std::collections::HashMap;
use std::sync::OnceLock;

/// Toolsets auto-loaded when the server starts.
///
/// Kept minimal so that baseline `tools/list` context stays small (20 tools
/// including meta-tools ≈ 2K tokens). The LLM expands its toolbelt on demand
/// via `load_toolset(...)`.
///
/// Starter choices:
/// - `project` — needed to open / create / save any project
/// - `config` — user preferences, design rules; call `load_user_config` at session start
pub static STARTER_KIT: &[&str] = &["project", "config"];

pub static ALL_TOOLSETS: &[ToolsetMeta] = &[
    ToolsetMeta {
        name: "project",
        description: "Create, open, save, rename, snapshot KiCAD projects, and launch the live schematic viewer",
        category: "project",
        tool_count: 7,
    },
    ToolsetMeta {
        name: "editor_navigation",
        description: "Observe and semantically navigate exact KiCad editor, document, sheet, selection, and cross-probe context",
        category: "project",
        tool_count: 5,
    },
    ToolsetMeta {
        name: "sch_components",
        description: "Add, edit, move, rotate, and delete schematic symbols",
        category: "schematic",
        tool_count: 18,
    },
    ToolsetMeta {
        name: "sch_wiring",
        description: "Wires, net labels, power symbols, junctions, no-connects, pin-to-pin connections",
        category: "schematic",
        tool_count: 20,
    },
    ToolsetMeta {
        name: "sch_bus",
        description: "Buses, bus entries, and fanning a group of pins out onto a bus",
        category: "schematic",
        tool_count: 4,
    },
    ToolsetMeta {
        name: "sch_analysis",
        description: "Net connectivity, pin queries, trace paths, overlap/orphan detection, junction dots and what meets at each, and design-wide net members, undriven nets and sheet-removal dry runs from KiCad's netlist",
        category: "schematic",
        tool_count: 19,
    },
    ToolsetMeta {
        name: "sch_batch",
        description: "Bulk add, edit, delete, and move schematic elements in one call, and prune the junction dots KiCad's rule does not call for",
        category: "schematic",
        tool_count: 15,
    },
    ToolsetMeta {
        name: "sch_export",
        description: "Export schematic to SVG/PDF/PNG/netlist, run ERC, and synchronize a live PCB",
        category: "schematic",
        tool_count: 10,
    },
    ToolsetMeta {
        name: "sch_hierarchy",
        description: "Sheet files and hierarchical sheets: create a schematic file and set its page size, add/edit/move/delete/duplicate a sheet, hierarchy and page-numbering queries, import/add/edit/delete sheet pins, pin/label sync validation, re-pointing a label in place",
        category: "schematic",
        tool_count: 15,
    },
    ToolsetMeta {
        name: "pcb_board",
        description: "Board outline, layers, zones (one or a batch), mounting holes, board text, batch silkscreen/fab lines, rectangles and texts, SVG logo import",
        category: "pcb",
        tool_count: 16,
    },
    ToolsetMeta {
        name: "pcb_components",
        description: "Place, refresh, move, rotate, flip, align, duplicate and repair PCB footprints; inspect pads; inspect, edit and delete a placed footprint's graphics",
        category: "pcb",
        tool_count: 20,
    },
    ToolsetMeta {
        name: "board_analysis",
        description: "Layout adequacy analyses of the saved board: zone hygiene, IPC-2152 current capacity, DC IR drop, stitching vias, decoupling distance, thermal pads, IPC-2221B voltage spacing, net lengths and skew",
        category: "pcb",
        tool_count: 8,
    },
    ToolsetMeta {
        name: "pcb_fields",
        description: "Inspect and edit live footprint text, visibility, documentation-layer placement and custom properties; set placed pads' fabrication properties on a closed board",
        category: "pcb",
        tool_count: 4,
    },
    ToolsetMeta {
        name: "pcb_routing",
        description: "Traces, vias, batch routing and deletion, copper pours and their deletion, net classes, differential pairs, and strict Specctra SES import",
        category: "pcb",
        tool_count: 19,
    },
    ToolsetMeta {
        name: "native_routing",
        description: "Native autorouter on the saved board: copper and pad queries with exact geometry, layer renders and tiled renders with plan overlays and markers, a shape lint of the board's copper (acute bends, jogs, hairpins, T-junctions, via and pad doglegs) and exact-checked via-dogleg fix plans, connectivity with island membership, terminal-access audit, plane-via fanout, tap vias for named pads, power-trunk planning with run-length regularization, hand-specified routes (vertices or a parallel offset, anchored on pads and vias), exact rule check of one or several routing files, and the whole route pipeline in-process or as a resumable background job that writes an add_routing plan; then the plan applied to the open board with a KIID ledger, KiCad's DRC read back onto it, and the refilled reference plane checked under a class's tracks",
        category: "pcb",
        tool_count: 20,
    },
    ToolsetMeta {
        name: "placement",
        description: "Placement quality and automation: score with named deductions, plan decoupling rows and BGA fanouts, first placement, force-directed refinement, reference-designator placement",
        category: "pcb",
        tool_count: 7,
    },
    ToolsetMeta {
        name: "pcb_export",
        description: "Gerber, PDF, SVG, 3D model, 3D render from any view (ray-traced PNG/JPEG), BOM, Specctra DSN, pick-and-place, DRC, DXF/GenCAD/IPC-2581/ODB++",
        category: "pcb",
        tool_count: 15,
    },
    ToolsetMeta {
        name: "library",
        description: "Search, register, and author symbol and footprint libraries — create and edit symbols, create footprints, edit pads, graphics, metadata and 3D models",
        category: "library",
        tool_count: 18,
    },
    ToolsetMeta {
        name: "integration",
        description: "JLCPCB parts database, local Freerouting MCP routing, datasheet URLs",
        category: "integration",
        tool_count: 12,
    },
    ToolsetMeta {
        name: "verification",
        description: "DRC, design rules, layer constraints, conditional custom rules, clearance checks, KiCAD UI control (ERC is in sch_export)",
        category: "verification",
        tool_count: 15,
    },
    ToolsetMeta {
        name: "config",
        description: "User preferences, project rules, design rules, fab constraints — call load_user_config at session start",
        category: "config",
        tool_count: 7,
    },
    ToolsetMeta {
        name: "design_review",
        description: "AI-powered design audits: decoupling, connections, power rails, DFM, BOM health",
        category: "review",
        tool_count: 6,
    },
    ToolsetMeta {
        name: "templates",
        description: "Reference circuit library: USB-C, LDO, buck converter, STM32, I2C, LED — verified component values",
        category: "templates",
        tool_count: 4,
    },
    ToolsetMeta {
        name: "manufacturing",
        description: "Design-to-fab pipeline: export Gerber+BOM+positions package, validate for fab house, estimate cost",
        category: "manufacturing",
        tool_count: 3,
    },
];

static TOOL_CATALOGUE: OnceLock<HashMap<&'static str, Vec<ToolDef>>> = OnceLock::new();

fn tool_catalogue() -> &'static HashMap<&'static str, Vec<ToolDef>> {
    TOOL_CATALOGUE.get_or_init(|| {
        ALL_TOOLSETS
            .iter()
            .map(|toolset| {
                let tools = build_tools_for(toolset.name)
                    .unwrap_or_else(|| panic!("no tool builder for '{}'", toolset.name));
                (toolset.name, tools)
            })
            .collect()
    })
}

/// Return cached ToolDefs for a given toolset name, or None if unknown.
/// Clones share each definition's compiled input validator through `Arc`.
pub fn tools_for(name: &str) -> Option<Vec<ToolDef>> {
    tool_catalogue().get(name).cloned()
}

fn build_tools_for(name: &str) -> Option<Vec<ToolDef>> {
    use crate::tools::*;
    match name {
        "project" => Some(project::tools()),
        "editor_navigation" => Some(editor_navigation::tools()),
        "sch_components" => Some(sch_components::tools()),
        "sch_wiring" => Some(sch_wiring::tools()),
        "sch_bus" => Some(sch_bus::tools()),
        "sch_analysis" => Some(sch_analysis::tools()),
        "sch_batch" => Some(sch_batch::tools()),
        "sch_export" => Some(sch_export::tools()),
        "sch_hierarchy" => Some(sch_hierarchy::tools()),
        "pcb_board" => Some(pcb_board::tools()),
        "pcb_components" => Some(pcb_components::tools()),
        "pcb_fields" => Some(Vec::from(pcb_fields::tools())),
        "board_analysis" => Some(board_analysis::tools()),
        "pcb_routing" => Some(pcb_routing::tools()),
        "native_routing" => Some(route_native::tools()),
        "placement" => Some(placement::tools()),
        "pcb_export" => Some(pcb_export::tools()),
        "library" => Some(library::tools()),
        "integration" => Some(integration::tools()),
        "verification" => Some(verification::tools()),
        "config" => Some(config::tools()),
        "design_review" => Some(design_review::tools()),
        "templates" => Some(templates::tools()),
        "manufacturing" => Some(manufacturing::tools()),
        _ => None,
    }
}
