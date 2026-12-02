# Konnect — Tool Directory

Canonical reference for every MCP tool exposed by Konnect. Generated from the Rust source (not from hand-maintained prose), so it reflects what the binary actually serves.

**Source of truth**
- Toolset metadata + declared counts: `crates/konnect-core/src/router/registry.rs` (`ALL_TOOLSETS`)
- Meta-tool definitions: `crates/konnect-core/src/router/meta_tools.rs` (`meta_tool_descriptions()`)
- Per-tool names + descriptions: `crates/konnect-core/src/tools/<toolset>.rs` (each `tool!(…)` in the `tools()` vec)

Compatibility notes for removed or narrowed arguments are recorded in
[`docs/API_MIGRATIONS.md`](docs/API_MIGRATIONS.md).

## Overview

- **24 toolsets** organized into 10 categories
- **287 registered tools** + **7 always-visible meta-tools** = **294 total**
- **Discovery pattern**: the server pre-loads only the **starter kit** (`project`, `config`) so baseline `tools/list` costs ~2K tokens instead of ~23K. The LLM reads `list_toolboxes` → calls `load_toolset(name)` to expose additional tools on demand; `unload_toolset(name)` prunes them. `tools/list_changed` is notified on every mutation. If the LLM calls a tool whose toolset isn't loaded, the error names the owning toolset so recovery is a single `load_toolset` hop. `load_toolset` also accepts an array of names to load several toolsets with a single `tools/list` refresh.
- **Observability**: every `tools/call` is recorded — ring buffer of the last 100 calls + per-tool counters + JSONL at `<konnect dir>/logs/calls.jsonl`. The LLM self-diagnoses via `get_recent_calls` and `server_stats`.

## Meta-tools (always visible)

Seven cross-platform tools, grouped into *discovery/routing*, *observability*,
and *runtime diagnostics*. The standalone Unix executable running exclusively
over stdio also advertises `reload_server`; embedded, HTTP, mixed-transport,
and Windows servers do not.

### Discovery / routing

| Tool | Purpose |
|------|---------|
| `list_toolboxes` | List all 24 toolsets with category, tool count, and whether each is currently loaded. The LLM's starting point. |
| `load_toolset` | Load a toolset by name to expose its tools in `tools/list`. Returns the list of tools added. |
| `unload_toolset` | Unload a toolset to prune its tools from `tools/list`. Use when switching tasks to keep context small. |
| `get_active_toolsets` | Return the currently loaded toolsets and how many tools each provides. |

### Observability

| Tool | Purpose |
|------|---------|
| `get_recent_calls` | Last N tool calls (newest first) — `call_id`, tool, toolset, duration, status (ok/error/not_found), `error_kind`. The LLM's debug log. Default limit 20, max 100. |
| `server_stats` | Uptime, total/error call counts, per-tool totals + errors, and the JSONL log path. |

### Runtime diagnostics

| Tool | Purpose |
|------|---------|
| `get_installation_info` | Report the serving build version and commit, executable path, verified install source, on-disk binary version, KiCad CLI version, redacted IPC endpoint, proven stale-process evidence, platform-specific restart guidance, and whether installed skills, agents, and hooks match this build's bundle. |

### Unix stdio maintenance

| Tool | Purpose |
|------|---------|
| `reload_server` | After explicit confirmation, open and validate the on-disk Konnect binary, preserve the original argv (including `--config`), flush the reply, stop accepting requests, release process bookkeeping, recheck the candidate identity at the final handoff, and replace the current standalone Unix stdio process image. Linux executes the open file directly. Same-version development rebuilds require `allow_same_version=true`; downgrades are refused. |

---

## Project

### `project` · 7 tools
**Purpose:** Create, open, save, rename, snapshot KiCAD projects, and launch the live schematic viewer.
**Source:** [`crates/konnect-core/src/tools/project.rs`](crates/konnect-core/src/tools/project.rs)

| Tool | Description |
|------|-------------|
| `create_project` | Create a new KiCAD project at the given path. Creates the directory, a blank `.kicad_pro`, empty `.kicad_sch`, and blank `.kicad_pcb`; refuses to replace any existing project file. |
| `open_project` | List PCB documents open in the running KiCad UI and optionally check a specific `.kicad_pro` or `.kicad_pcb` path over IPC; when KiCad does not answer, `ipc_failure` names why. Every KiCad process is asked, not only the configured endpoint: `endpoints` lists each endpoint that answered with the boards it holds, and `requested_endpoint` names the one holding the requested board. |
| `save_project` | Save the currently open PCB board file via KiCAD IPC. Requires KiCAD to be running with IPC enabled. |
| `get_project_info` | Read project metadata from a `.kicad_pro` file. Returns name, schematic/PCB paths, last-modified time, project-file format version, and the generator versions recorded by the sibling design files. |
| `rename_project` | Rename the `.kicad_pro`/`.kicad_sch`/`.kicad_pcb`/`.kicad_prl` files *and* the internal references that carry the old name. Renaming the files alone makes KiCad treat the design as unannotated, losing every reference designator, because each symbol instance stores `(project "name")`. Supports `dry_run`. |
| `snapshot_project` | Export the schematic and PCB to PDF as a timestamped snapshot/checkpoint. Useful before major edits. |
| `open_schematic_viewer` | Launch the live schematic viewer (SVG with auto-refresh on file change). Use after placing components so the user can see changes in real time. |

### `editor_navigation` · 5 tools
**Purpose:** Observe and semantically navigate exact KiCad editor, document, sheet, selection, and cross-probe context.
**Source:** [`crates/konnect-core/src/tools/editor_navigation.rs`](crates/konnect-core/src/tools/editor_navigation.rs)

| Tool | Description |
|------|-------------|
| `get_editor_state` | Observe the configured KiCad IPC endpoint's running version, addressable schematic/PCB editors, exact open document identities, capability availability, and explicit active-context limitations. |
| `get_editor_selection` | Read the selection from one exact editor, project, document, and hierarchical sheet instance with stable KIID/UUID identities and document-readback freshness checks. |
| `resolve_navigation_target` | Resolve an exact open project/document/sheet object by stable KIID, or by a human reference only when saved KiCad structure yields one unambiguous candidate. |
| `mutate_editor_selection` | Clear, add to, or remove from one exact editor selection after saved-object validation; report success only when a fresh typed selection readback proves the complete requested set transition. |
| `resolve_cross_probe_target` | Resolve an exact schematic-symbol/PCB-footprint destination in either direction from saved KiCad symbol-path linkage, while proving both explicit live document contexts and performing no activation or selection. |

---

## Schematic

### `sch_components` · 18 tools
**Purpose:** Add, edit, move, rotate, and delete schematic symbols.
**Source:** [`crates/konnect-core/src/tools/sch_components.rs`](crates/konnect-core/src/tools/sch_components.rs)

| Tool | Description |
|------|-------------|
| `add_schematic_component` | Add a symbol from a KiCAD library to the schematic. Snaps to the 1.27mm grid, copies the library Value and Footprint unless explicitly overridden, preserves every saved hierarchy instance, and reports committed-file readback. Refuses stale instance metadata before writing. |
| `delete_schematic_component` | Remove a component and all of its placed units by reference designator, with the junction dots its pins leave unjustified by KiCad's junction rule. |
| `edit_schematic_component` | Update shared fields consistently across every placed unit of a component, and move or hide any field's text. `datasheet` adds the built-in Datasheet field, hidden, to a unit that lacks it. |
| `get_schematic_component` | Get shared properties and every placed unit's position for a component. |
| `list_schematic_components` | List all symbol instances with positions, values, footprints, and properties. |
| `move_schematic_component` | Move the lowest-numbered unit to a new position and translate every other unit by the same delta. Does NOT adjust connected wires. Junction dots are re-judged, and a no-connect flag travels with the pin it protects. |
| `rotate_schematic_component` | Set the lowest-numbered unit's absolute rotation and rotate every other unit by the same delta. Does NOT adjust connected wires; junction dots are re-judged where the pins turned, and a no-connect flag travels with the pin it protects. |
| `move_connected` | Move a symbol and stretch/shrink connected wire stubs to preserve connections. |
| `move_region` | Move all symbols within a bounding box by a given offset. |
| `annotate_schematic` | Number `?` designators the way eeschema's Tools → Annotate does (first free number in the project, ascending X per sheet instance, numbers reserved across every instance in the file, both places written). The units of one multi-unit part share one designator. Separate parts sharing a designator are reported as `unresolved` with a `partial` outcome, or renumbered with `resolve_duplicates`; a shared designator that could be a package is never renumbered. Annotates one project's instance records (`project`, default the schematic's owner). Konnect's own implementation; kicad-cli has no annotate command. |
| `get_schematic_pin_locations` | Get exact (X,Y) coordinates of every pin on every placed unit, accounting for rotation/mirroring, plus each pin's `orientation_degrees` and `length_mm`. |
| `batch_get_schematic_pin_locations` | Get pin locations for multiple components in a single file read, with the same per-pin fields. |
| `add_component_annotation` | Add or update a custom property across every placed unit of a component. |
| `group_components` | Add or update a group property across every placed unit of multiple components. |
| `replace_component` | Replace every placed unit's `lib_id` while preserving and validating its unit number. `drop_orphaned_no_connects` deletes, in the same write, the no-connect flags on pins the new symbol lacks instead of refusing. |
| `update_symbols_from_library` | Re-embed placed symbols' definitions from their libraries, like KiCad's "Update Symbols from Library". Refuses a symbol whose pins moved or disappeared (wires attach at pin coordinates) unless `allow_pin_moves` is set; then every moved pin end is listed with what it left behind (`left_dangling`), and `drag_connections` carries those wires, labels and no-connect flags to the new ends, keeping wires orthogonal. |
| `reset_schematic_field_positions` | Move each symbol's Reference and Value text back to its library anchor, through the symbol's rotation — KiCad's "Reset field text positions". Repairs sheets whose fields sit at a uniform offset. |
| `get_schematic_view` | Render a sheet with kicad-cli and return the path to the SVG it wrote. There is no PNG — KiCad has no schematic rasteriser. The file lands in a temp directory; use `export_schematic_svg` to choose the location. |

### `sch_wiring` · 20 tools
**Purpose:** Wires, net labels, power symbols, junctions, no-connects, pin-to-pin connections.
**Source:** [`crates/konnect-core/src/tools/sch_wiring.rs`](crates/konnect-core/src/tools/sch_wiring.rs)

| Tool | Description |
|------|-------------|
| `add_wire` | Add a wire segment (H or V) between two points. T-junctions are auto-detected and junction dots inserted. |
| `batch_add_wire` | Add multiple wire segments in a single file read/write cycle. |
| `delete_schematic_wire` | Delete a wire segment by UUID or by matching start/end coordinates, pruning the junction dots it leaves unjustified by KiCad's junction rule (fewer than three exits: a corner, a straight join, a lone wire, a wire end on a pin). |
| `batch_delete_schematic_wire` | Delete multiple wire segments in a single file read/write cycle, pruning the junction dots they leave unjustified by KiCad's junction rule. |
| `split_wire_at_point` | Split a wire at a given point into two segments. A junction dot goes at the split only where KiCad's junction rule calls for one (another wire ending there, a pin or a sheet pin); `junction_added` says which. |
| `add_schematic_net_label` | Add a net label (`net_label`, `global_label`, or `hierarchical_label`). |
| `delete_schematic_net_label` | Delete a net label by net name and position. |
| `rotate_schematic_label` | Rotate a net label to a new angle and update its justify direction. |
| `move_labels_by_offset` | Move all labels matching a net name by a given X/Y offset. |
| `batch_rotate_labels` | Rotate multiple labels, each named by net and position as `list_schematic_labels` reports them. `rotated` counts only the labels rotated; one not found is listed in `errors` (`failed_count`) and left as it was. |
| `add_power_symbol` | Add a power symbol (VCC, GND, etc.). Snaps to the 1.27mm grid like the other placers and reports the placed coordinates. Auto-numbers the internal `#PWR` reference to the lowest number free on the sheet. Preserves every saved hierarchy instance and reports committed-file readback; refuses stale instance metadata before writing. |
| `add_no_connect` | Add a no-connect flag (X marker) to an unconnected pin endpoint. |
| `delete_no_connect` | Remove a no-connect flag at a given position. |
| `batch_delete_no_connect` | Delete multiple no-connect flags in a single file read/write cycle. |
| `batch_add_no_connect` | Add multiple no-connect flags in one write. Marking one MCU's unused pins is routinely 15–20 flags. |
| `add_junction` | Add a junction dot at a point where wires cross or T-intersect. |
| `batch_add_junction` | Add multiple junction dots in a single file read/write cycle. |
| `connect_to_net` | Connect a pin to a named net by adding a short wire stub + net, global or hierarchical label. Name the pin (reference + pin_number) or give its coordinates; the stub direction defaults to `auto`, pointing away from the symbol body. `label_orientation: along_stub` turns the label along a vertical stub (90 up, 270 down); `shape` sets a global or hierarchical label's shape, or `from_pin` takes it from the pin's type. Junction dots follow KiCad's rule. |
| `connect_pins` | Connect two component pins by reference+pin number. Looks up pin coordinates and routes a wire. |
| `add_schematic_connection` | Connect two schematic points directly with a wire (auto H+V routing). Use `connect_pins` if you have references instead of coordinates. |

### `sch_bus` · 4 tools
**Purpose:** Buses, bus entries, and fanning a group of pins out onto a bus.
**Source:** [`crates/konnect-core/src/tools/sch_bus.rs`](crates/konnect-core/src/tools/sch_bus.rs)

| Tool | Description |
|---|---|
| `add_bus` | Add a bus segment. Geometrically a wire; KiCad treats it as a bus, carrying the members named by the bus label (`NAME[1..6]` or `{A B C}`). Wires join it only through a bus entry. |
| `batch_add_bus` | Add multiple bus segments in one file read/write cycle. |
| `add_bus_entry` | Add the 45° tick that connects a wire to a bus. Required — a wire and bus that merely touch are *not* connected. `x`/`y` are the wire-side end; `direction` picks which corner the tick runs to (`down_right` default, `down_left`, `up_right`, `up_left`). |
| `connect_pins_to_bus` | Fan a set of pins onto a bus: wire stub + bus entry + member label per pin. Bus membership is by name, so the label is part of the connection, not decoration. |

### `sch_analysis` · 19 tools
**Purpose:** Net connectivity, pin queries, trace paths, overlap/orphan detection, junction dots and what meets at each, and design-wide net members, undriven nets and sheet-removal dry runs from KiCad's netlist.
**Source:** [`crates/konnect-core/src/tools/sch_analysis.rs`](crates/konnect-core/src/tools/sch_analysis.rs); the design-wide tools (`get_net_members`, `plan_sheet_removal`, `find_undriven_nets`) in [`crates/konnect-core/src/tools/design_nets.rs`](crates/konnect-core/src/tools/design_nets.rs); `list_schematic_junctions` in [`crates/konnect-core/src/tools/sch_junctions.rs`](crates/konnect-core/src/tools/sch_junctions.rs)

| Tool | Description |
|------|-------------|
| `list_schematic_wires` | List all wire segments with start/end coordinates and UUIDs. |
| `list_schematic_nets` | List all distinct net names from net labels, global labels, and power symbols. |
| `list_schematic_labels` | List all label instances (net/global/hierarchical) with positions, names, and types, and each one's `uuid`, `kind` (its S-expression tag), rotation, `justify` and `shape`: the UUID names it to `batch_delete`, net and position to `edit_schematic_label`, `rotate_schematic_label` and `batch_rotate_labels`. |
| `get_net_connections` | Get all pins and labels connected to a named net, in this file only; `coverage` says when the net continues beyond it. |
| `get_net_connectivity` | Build the full connectivity graph for a net using union-find. Returns wires, labels, and T-junction locations in this file; `coverage` says when the net continues beyond it. |
| `get_pin_connections` | Get the net connected to a specific pin by tracing wires from the pin endpoint. |
| `get_pin_net_name` | Return just the net name for a specific pin on a component. |
| `get_component_nets` | Get all nets connected to every pin of a component. |
| `get_net_components` | Get all components (and their pins) connected to a named net in this file. `coverage` says when that cannot be the whole net: the sheet has child sheets, a global label, power symbol or hierarchical label names it, or nothing on the sheet does. |
| `trace_from_point` | Trace connectivity from any (X,Y) point — returns the wires, labels, component pins and junction dots at that point, and the net it belongs to. Hierarchical sheet pins and no-connect flags are not reported, so an empty pins_here does not prove a wire dangles. |
| `find_orphan_items` | Find dangling wire ends, floating labels, and unconnected pin endpoints. Pins, sheet pins, junctions, and no-connect flags all count as connections. |
| `list_schematic_junctions` | List every junction dot on a sheet with its UUID and what meets there: each wire (UUID, whether it ends at the dot or runs through, and the way it leaves), each component pin and sheet pin, and any label or no-connect flag. Each dot carries KiCad's verdict: `needed` where three or more distinct exits meet, `unneeded` on a corner, straight join, lone wire or wire end on a pin, `duplicate` for a second dot on one point; dots touching a bus are not judged. Read-only. |
| `find_shorted_nets` | Detect accidentally merged nets — distinct net names that KiCad nets together, through a wire path they share or through a name that joins their segments. |
| `find_single_pin_nets` | Find nets that reach at most one pin — often a missing counterpart, an orphan label, or a stub left by a deleted component. Component pins and hierarchical sheet pins count; a power symbol's own pin names the rail rather than consuming it and does not. Reports the pin and label counts, and every label kind that named the net. Read per sheet: a net a global, hierarchical or power label can carry off this one is flagged cross_sheet_unverified, and `coverage` says so for the response as a whole. |
| `get_connected_items` | Get all wires, labels, and components connected to a given component by tracing each of its pins. |
| `get_net_members` | Everything on a net across the whole sheet hierarchy: every component pin (reference, pin number and name, electrical type, sheet file and path), every label (kind, sheet, position, rotation, shape), power symbols, PWR_FLAGs and sheet pins, and what drives the net (for a rail, by KiCad's power rule, with any resistor on its supply path named). Connectivity is KiCad's own (kicad-cli netlist of the saved files); labels come from walking the sheet tree. Match by net name, label text or `net_glob`; nets KiCad does not export because they reach no pin are found through their labels. Summary inline, full result in `output`. |
| `plan_sheet_removal` | Read-only dry run of deleting sheets: KiCad netlists a temporary copy of the hierarchy with the sheet blocks removed. Reports each net crossing the boundary, what remains, whether it keeps a source, inputs left without a driver, dead rails with the power-input pins they strand (`findings.dead_rails`), rails kept only through a resistor, orphaned pull-ups, open-drain nets losing their pull-up rail, nets reduced to one pin or label, nets that lose their drive one series part away, and the nets entirely inside. A net with a power-input pin is a rail, judged as KiCad's ERC judges one: only a power-output pin, a PWR_FLAG or a series feed from another driven rail supplies it, never a pull-up to a logic output. Nothing in the project is written. |
| `find_undriven_nets` | Design-wide check for nets with no source, which ERC does not report: no driving pin, PWR_FLAG or connector, and no series path from a push-pull output or connector. Rails (nets with a power-input pin) follow KiCad's power rule: only a power-output pin, a PWR_FLAG or a series feed from another driven rail supplies one, and a dead rail lists the power-input pins it leaves unsupplied. Lists undriven nets with their pins and labels, nets that reach no pin, and global labels used once; nets held only by a pull resistor (`biased`), by a pin that may be driven inside its part (`indeterminate`), and rails fed only through a resistor are counted and named. |
| `check_schematic_overlaps` | Find collisions using transformed symbol drawings and pins (excluding free text), with a reported origin fallback when geometry is unavailable. |

### `sch_batch` · 15 tools
**Purpose:** Bulk add, edit, delete, and move schematic elements in one call, and prune the junction dots KiCad's rule does not call for.
**Source:** [`crates/konnect-core/src/tools/sch_batch.rs`](crates/konnect-core/src/tools/sch_batch.rs); `prune_schematic_junctions` in [`crates/konnect-core/src/tools/sch_junctions.rs`](crates/konnect-core/src/tools/sch_junctions.rs)

| Tool | Description |
|------|-------------|
| `batch_connect_to_net` | Connect many pins to nets by adding labels at each endpoint, oriented away from the symbol body: one net for the call, or each pin its own `net`, `label_type`, `shape` and `label_orientation` (a pin-to-net map in one call). `stub_length`, `direction`, `label_type`, `shape` and `label_orientation` give `connect_to_net`'s stub and label for every pin. Every pin is checked first; an unknown pin, bad option or pin already on another net refuses the call with a result per pin and writes nothing. Junction dots follow KiCad's rule. Single read → all edits → single write. For IC and connector pins whose nets leave the block or sheet, not for wiring a block: a two-pin part labelled on both pins is reported in `drawing_style.label_only_parts`. |
| `batch_delete` | Delete multiple schematic items (wires, labels, junctions, components) by UUID or reference — single file write. Junction dots the deleted wires, components and sheets leave unjustified by KiCad's junction rule go in the same write (`junctions_pruned_uuids`). |
| `bulk_move_schematic_components` | Move multiple components by a uniform dx/dy offset in a single atomic write. Junction dots are re-judged, and a no-connect flag travels with the pin it protects. |
| `batch_edit_schematic_components` | Update fields on multiple schematic components in one atomic write. Set `create_missing: true` to create missing custom fields on every placed unit; built-in fields remain update-only. Per-field `updated_units` and `created_units` report what happened. |
| `batch_delete_schematic_components` | Delete multiple components by reference designator in a single atomic write, with the junction dots their pins leave unjustified by KiCad's junction rule. |
| `connect_passthrough` | Add a wire stub and matching net label at a point to route a signal through a region without drawing a full path. Direction defaults to `auto`. |
| `add_schematic_text` | Add a text annotation (non-net label) to the schematic at a given position. Aligns the text against that position with `justify`, per axis and defaulting to `left bottom` as KiCad does; an omitted axis is centred, and `center` centres both. Takes `bold`, `italic`, `thickness` and `color` for the font. |
| `list_schematic_texts` | List a sheet's free text annotations (top-level `(text …)` items): text, position, rotation and UUID; `contains` filters by substring. Labels, fields and text boxes are not included. Read-only. |
| `delete_schematic_text` | Delete one free text annotation by UUID, or by exact text with its x/y position; refuses, changing nothing, unless exactly one matches. |
| `get_schematic_layout` | Return component positions and transformed drawing/pin bounds (excluding free text), reporting unresolved geometry; optionally include wires and labels. |
| `validate_wire_connections` | Check all wire endpoints for floating ends not connected to a pin, label, or another wire. |
| `validate_component_connections` | Check that every non-passive pin has at least one wire or label connected. Reports unconnected pins. |
| `batch_place_components` | Place multiple symbols from KiCAD libraries in one write with committed-file readback. Copies each library Value and Footprint unless that entry explicitly overrides it, preserves every saved hierarchy instance, and preflights stale metadata before any placement. Pass explicit references -- there is no auto-numbering; an omitted reference becomes '?' like an eeschema-unannotated symbol, same as `add_schematic_component`. |
| `batch_connect_pins` | Connect multiple component pin pairs by reference and pin number, in a single file read/write cycle. |
| `prune_schematic_junctions` | Remove every junction dot on a sheet that KiCad's junction rule does not call for (fewer than three exits, or a second dot on one point) in one atomic write, reporting each by UUID with what met there. Dots touching a bus, and dots whose verdict could depend on unresolved library pins, are kept and listed. `dry_run` reports without writing. |

### `sch_export` · 10 tools
**Purpose:** Export schematic to SVG/PDF/PNG/netlist, run ERC, and synchronize a live PCB.
**Source:** [`crates/konnect-core/src/tools/sch_export.rs`](crates/konnect-core/src/tools/sch_export.rs)

| Tool | Description |
|------|-------------|
| `export_schematic_svg` | Export a schematic sheet to SVG using kicad-cli, with optional monochrome rendering and colour theme. |
| `render_schematic_png` | Render a sheet to PNG: kicad-cli SVG rasterized in-process with deterministic stroke-font rendering. Returns the path and actual pixel dimensions; `inline` adds base64 content so the caller can inspect its own output. |
| `set_visual_baseline` | Capture the current render of a sheet as its visual baseline under the project's `.konnect/baselines/`, recording the source hash and renderer identity. |
| `compare_visual_baseline` | Re-render at the baseline's width and report pixel drift vs a 2% threshold, with the changed region's bounding box; "no baseline stored" is an explicit result, and a stale-renderer baseline is flagged, never silently trusted. |
| `export_schematic_pdf` | Export a schematic to PDF using kicad-cli, optionally monochrome or limited to the root sheet. |
| `generate_netlist` | Generate a KiCAD netlist file from the schematic using kicad-cli. |
| `export_netlist_summary` | Return a human-readable JSON netlist summary (components, nets, pin counts). Nets come from labels and power symbols. Reads this file only; `coverage` says when its nets continue on other sheets. Does not require kicad-cli. |
| `run_erc` | Run the Electrical Rules Check via kicad-cli and return violations filtered by severity. A report that is not in kicad-cli's ERC shape is an error, never zero violations. |
| `fix_connectivity` | Scan for near-miss wire endpoints within `snap_tolerance` of a pin/label and snap them into place. Supports `dry_run`. |
| `update_pcb_from_schematic` | Plan or atomically apply saved schematic hierarchy changes to the live KiCad PCB. Defaults to a non-mutating dry run; apply requires its exact plan revision. Preserves placement, routing, board-only footprints, and footprint artwork. A symbol with no footprint assigned is reported under `unassigned_footprints` and the sync proceeds for every other component. A library footprint that cannot be placed, or a connected pad its footprint does not have, makes the dry run a conflict whose diagnostics name the footprint and every part that needs it. A pad whose net changes while its old or new net has routed copper is a `routed_pad_net_change` conflict carrying `pad` and, by UUID, every track, arc or via touching it (`touching_copper`), or saying that only copper elsewhere on the net and zone fills are involved. `accept_pad_net_changes` (live backend; `REFERENCE.PAD` names) plans such a change when no track, arc or via touches the pad and reports `refill_needed`; the plan revision covers the list, so apply passes the same list. `backend: "closed_pad_nets"` makes pad net changes only, in the saved board with KiCad closed, rewriting just the changed pads' `(net …)` clauses; it is the path for footprints whose pad fabrication properties the live update refuses to rebuild. |

### `sch_hierarchy` · 15 tools
**Purpose:** Sheet files and hierarchical sheets: create a schematic file and set its page size, add/edit/move/delete/duplicate a sheet, hierarchy and page-numbering queries, import/add/edit/delete sheet pins, pin/label sync validation, re-pointing a label in place.
**Source:** [`crates/konnect-core/src/tools/sch_hierarchy.rs`](crates/konnect-core/src/tools/sch_hierarchy.rs); `edit_schematic_label`'s handler is in [`crates/konnect-core/src/tools/sch_wiring.rs`](crates/konnect-core/src/tools/sch_wiring.rs) with the other label tools

| Tool | Description |
|------|-------------|
| `create_schematic` | Create a new blank `.kicad_sch` schematic file, on A4 unless another paper size is given. Use `set_schematic_page` to change it later. |
| `set_schematic_page` | Set the sheet's paper size (A0–A5, A–E, US Letter/Legal/Ledger) and orientation. Returns the size in mm — content outside the frame still exports and still nets up, so a too-small page is a silent defect. |
| `add_hierarchical_sheet` | Insert a hierarchical sheet into a parent schematic, linking it to a child `.kicad_sch` file. Creates the child file if it doesn't exist, or links to an existing one (multi-instance reuse). Patches existing symbols' instance paths if the linked file already has components. |
| `edit_sheet` | Rename, resize, reposition, or repoint (`Sheetfile`) an existing sheet. |
| `move_sheet` | Reposition a sheet on the parent canvas without touching any other field. Junction dots at its pins' old and new ends are judged by KiCad's junction rule in the same write. |
| `delete_sheet` | Remove a sheet reference from the parent schematic, with the junction dots on its pins that KiCad's junction rule no longer calls for. Does not delete the child file. |
| `duplicate_sheet` | Copy an existing sheet and its child file under a new name/file, offset from the source, with an independent internal UUID. Each copied symbol carries one instance entry, the new sheet's path, with the reference it has on the source. `renumber` moves the copy's references into another block (104 to 105 turns U10401 into U10501), refusing a reference outside the block or one the design already uses; `label_substitutions` rewrites the copy's label texts and lists every change. |
| `get_sheet_hierarchy` | Recursively walk the sheet tree, returning nested JSON with each sheet's name/file/uuid/position/size/page/pins and its own children. |
| `renumber_sheet_pages` | Walk the whole sheet tree and reassign sequential page numbers in depth-first order, fixing gaps left by delete/duplicate. |
| `import_sheet_pins` | Scan the child sheet's hierarchical_labels and auto-generate matching pins on the parent sheet block, skipping names that already have a pin — the primary way pins get created. Optional `side` (`right`, `left`, `top`, `bottom`, default `right`) picks the edge and sets each pin's rotation, which is what KiCad reads the edge from; a `right`/`left` stack runs down the edge, a `top`/`bottom` one across it. Pins stack after the pin that reaches furthest along that edge, so an existing gap is left alone rather than filled — one pin on the last slot therefore fills the edge, and the refusal says so rather than suggesting a resize. An occupied slot is never written over, including one held by a pin whose rotation names no edge or one the sheet shrank away from. The whole import is planned and validated before anything is written, and refused entire — nothing written — if it would run past a corner, because KiCad clamps such a pin back onto the box. |
| `add_sheet_pin` | Manually add a single pin to an existing sheet block. Optional `side` (`right`, `left`, `top`, `bottom`) selects the edge by writing the rotation KiCad reads it from, and makes the call validate `x`/`y` against that edge on both axes, corners included — an off-edge position is refused rather than written and then relocated by KiCad on load. Omitting `side` keeps the previous behavior: rotation `0` and no position check. `x`, `y`, and `side` in the response are read back off the saved pin. |
| `edit_sheet_pin` | Rename a pin, change its electrical type, reposition it along the sheet border, or move it to another edge with the optional `side` (`right`, `left`, `top`, `bottom`). `side` is judged against the position the pin ends up with, so `side` and `x`+`y` in one call are checked together. `changed_fields` names only what actually differs — restating the side a pin already has is an honest no-op that writes nothing — alongside `requested_fields` and the `pin` read back off the file. A pin that moves has the junction dots at its old and new ends judged by KiCad's junction rule in the same write. |
| `delete_sheet_pin` | Remove a single pin without touching the rest of the sheet. A junction dot the pin justified goes in the same write when KiCad's junction rule no longer calls for it. |
| `validate_sheet_pins` | Read-only. Walk the sheet tree and report unmatched hierarchical labels/pins and stored pin positions inconsistent with their rotation-selected edge or its span. Geometry findings identify the pin, stored position, expected edge and recovery action; no pins are repaired. |
| `edit_schematic_label` | Re-point one label in place: rename the label of `net` at (`x`, `y`) to `new_net`, keeping its position, rotation, justification, shape, fields and UUID; optionally change its shape (`new_shape`) or kind (`new_label_type`). Only the edited tokens change, and the result is read back before it is reported. |

---

## PCB

### `pcb_board` · 16 tools
**Purpose:** Board outline, layers, physical stackup, zones, mounting holes, board text, batch silkscreen/fab graphics, SVG logo import.
**Source:** [`crates/konnect-core/src/tools/pcb_board.rs`](crates/konnect-core/src/tools/pcb_board.rs)

| Tool | Description |
|------|-------------|
| `set_board_size` | Add a rectangular board outline of the given dimensions on the Edge.Cuts layer. Appends — clear the old edges with `delete_graphics` first. |
| `get_board_info` | Return metadata about the PCB: title, revision, company, paper size (with `paper_size_mm` dimensions on a custom User size), `layer_count`, `copper_layer_count`, and `net_count` (IPC, falls back to a file parse that counts from the tree, so KiCad 10 boards report real numbers instead of 0). |
| `get_board_extents` | Return the box enclosing the board's items, footprint text excluded. Reads the live board where it can (`board_source`); a saved-file answer names what it could not measure, and a live answer names each item class KiCad would not list (tables and generators on KiCad 10). |
| `get_layer_list` | Return the board's enabled layers: `name`, `display_name` and a `copper` flag, plus the file-backed `id`, `type` and optional `user_name`. IPC-first, so an unsaved stackup change in a live KiCad is visible; `board_source` (`auto`/`live`/`saved`) selects the board state and `sources` names where each part of the answer came from. |
| `get_board_stackup` | Read the physical stackup of the board KiCad holds open: each layer's type, thickness and material, dielectric εr and loss tangent, the copper finish, impedance control, edge settings, and the board thickness KiCad computes from the stack. `findings` lists unspecified fabrication values and, given `expected`, every value that differs from it. `source: "live"` (default) reads the open board with no file fallback; a value KiCad's answer does not carry (KiCad 10.0.4 omits finish, impedance, edge, layer enabled and dielectric sub-layers) is `null`/`not_reported`, never a default. `source: "saved"` reads the saved `(setup (stackup …))` and nominal `(general (thickness …))`, marked as excluding unsaved editor state. Read-only. |
| `set_closed_board_stackup` | Set the saved physical stackup of a board KiCad does not hold open (KiCad 10 cannot change a stackup over IPC): a complete ordered stack whose copper must be the enabled copper layers in physical order (not layer-ID order), with finish, impedance control and edge settings. Unrequested saved values — locks, materials, colors, sub-layers — are kept; the nominal board thickness changes only when asked and no ply is adjusted to meet it. Refuses duplicate/malformed clauses and clauses KiCad does not know. Dry run by default; apply needs its revision, re-proves the board closed and unlocked, writes once atomically and reads the bytes back. Only the stackup (and requested nominal-thickness) span changes. |
| `add_layer` | Add a new inner copper or technical layer to the board stack. Rejects a non-canonical layer name — KiCad refuses to open a board containing one. Use the canonical name and pass your own label as its user name. |
| `set_active_layer` | Return `unsupported_capability` without writing: active layer is editor-session state and the bundled stable KiCad IPC protocol exposes no supported mutation/readback. |
| `add_board_outline` | Add a rectangular Edge.Cuts outline with sharp or circular rounded corners, identically over IPC and file fallback. Appends — clear the old edges with `delete_graphics` first. |
| `delete_graphics` | Delete board graphics (lines, rects, arcs, circles, polys, curves, text, textboxes, dimensions) matching a UUID/layer/type filter; `dry_run` lists them instead. |
| `add_mounting_hole` | Add an NPTH mounting hole footprint at the specified position, under the MountingHole library name stock KiCad 10 ships for that drill; a drill with no shipped footprint is refused. On a live board the footprint's rule areas (keepouts) are created with it; a library zone KiCad's API cannot create exactly as the library defines it is refused with `plan_blocked` before anything is sent, and the closed-board path places it whole. |
| `add_board_text` | Add a silkscreen or fabrication text string to the board. |
| `add_board_graphics` | Add many lines, unfilled rectangles and texts to one non-copper layer in a single write: one KiCad `CreateItems` (one undo step) when KiCad holds the board, else one append to the saved file. Members come inline or from `graphics_file` (a JSON object with `lines`, `rects`, `texts`); every member is validated first and one bad member refuses the batch. Back-side text is mirrored; copper layers are refused. |
| `add_zone` | Add a copper fill zone polygon on a specified layer and net, with optional `holes` (cut-outs; live board only), `name`, `priority` and `pad_connection` (`solid`/`thermal`/`none`). Tries KiCad IPC first — a live board gets the zone through the API and a refill, so it appears immediately and is undoable — and falls back to an S-expression file insert only when no live KiCad answers, reporting `source` and a `warning` when it does. Refuses a net the board does not declare rather than binding copper to net 0, and refuses outright if KiCad answers but rejects the request. |
| `add_zones` | Add many copper zones in one call, each with `add_zone`'s fields (`net_name`, `layer`, `points`, `holes`, `clearance`, `min_width`, `name`, `priority`, `pad_connection`). Every zone is validated first; one bad zone refuses the batch, naming it (`zones[i].field`). A live board gets one `CreateItems` in one commit (one undo step) and one refill. With no live KiCad the saved file takes the whole batch in one compare-and-swap write (holes written as further polygons of the zone), every net must already be on the board and every layer a copper layer of it, and the written zones are read back by UUID; that path carries the file-edit warning. |
| `import_svg_logo` | Import an SVG file as filled silkscreen/copper artwork (curves flattened to polygons). Holes are kept under the path's fill rule (evenodd, or nonzero with the hole wound the other way), each joined to its outline by a zero-width slit as KiCad stores it. Artwork on a `B.*` layer is mirrored inside its placement box by default so it reads correctly from the back; `mirror` overrides, and the result reports `mirrored` and `mirror_source`. `<text>` is not imported: the result counts the skipped elements, and an SVG with nothing else is refused. |

### `pcb_components` · 20 tools
**Purpose:** Place, refresh, move, rotate, flip, align, duplicate and repair PCB footprints; inspect pads; inspect, edit and delete a placed footprint's graphics; edit its 3D models.
**Source:** [`crates/konnect-core/src/tools/pcb_components.rs`](crates/konnect-core/src/tools/pcb_components.rs)

| Tool | Description |
|------|-------------|
| `place_component` | Place a footprint through live KiCAD IPC when reachable, or use a revision-aware file fallback when no KiCAD process can hold the board open. The fallback preserves complete footprint content, writes the footprint's child zones at its position as KiCad saves them, and rejects duplicate references. On a live board the footprint's rule areas (keepouts) are created with it; a library zone KiCad's API cannot create exactly as the library defines it is refused with `plan_blocked` before anything is sent; the fallback (or `run_closed_board_edit` on an open board) places such a footprint whole. |
| `move_component` | Move a placed footprint through live KiCAD IPC when reachable, or use a revision-aware closed-board file fallback that carries the footprint's child zones with it. |
| `rotate_component` | Set a placed footprint's absolute rotation through live KiCAD IPC when reachable, or use a revision-aware closed-board file fallback that updates child angles and turns the footprint's child zones with it. |
| `set_component_placements` | Set X/Y positions and absolute rotations for multiple existing footprints atomically, using one live KiCAD update and one undo step or one revision-aware closed-board write. On a closed board a placement may name `layer` (`F.Cu`/`B.Cu`): that footprint is mirrored by the closed-board flip first (see `flip_component`), then placed; an open board or a footprint the flip cannot mirror refuses the whole batch, and the refusal names every blocking footprint with its reason. |
| `flip_component` | Set a placed footprint to F.Cu or B.Cu. On a board open in KiCad 10.0.6+, uses KiCad's native FlipItems IPC command, including the 3D-model transform. Falls back to a revision-aware file edit only when no live KiCad holds the board; an older reachable KiCad returns `unsupported_capability`. The file path mirrors pads (custom pads and their primitives, pad offsets, trapezoids, chamfers and per-side tenting included), graphics, fields and child zones with their fills as KiCad's own flip does, reversing inner copper layers by the board's stackup. It refuses, naming the footprint and the pad clause or child: a custom `(padstack …)`, a non-empty `(zone_layer_connections …)`, any other side-specific pad clause, a text box, dimension, image, table or barcode inside the footprint, a zone outline it cannot account for, and unsupported 3D-model geometry. |
| `delete_component` | Remove a footprint from the board via KiCAD IPC. |
| `edit_component` | Update a placed footprint's value via KiCAD IPC, or — with the exact board closed — inspect or edit its saved assembly `attributes` or its Reference field's presentation (`reference_field`: local or board position, text angle, width, height, stroke, visibility), or the place of its own zones (`library_zones`: an empty object plans, `restore: true` moves a zone that is the library's zone somewhere else back to the footprint's position, rotation and side and drops its stale fill; the repair for an `audit_manufacturing` finding of kind `misplaced_footprint_zone`). Saved edits change only the targeted spans. |
| `repair_corrupted_footprints` | Dry-run and atomically repair the exact legacy corruption from issue #244: anonymous layerless pads that replaced footprint drawing shapes. Restores the affected shapes from the registered library while preserving live placement, identity, pad nets and non-shape children; apply requires the dry-run revision and is one KiCAD undo commit. A footprint whose pads carry a fabrication property (`pad_prop_heatsink`, `pad_prop_bga`, …) is a `fabrication_property_rebuild_refused` conflict (`library_pad_parse_failed`, as before, when the library footprint itself carries it), on the dry run too, and nothing is repaired: the live update would re-create its pads without it. |
| `find_component` | Find a footprint by reference designator and return its position. |
| `update_footprints_from_library` | Plan or atomically apply KiCad's Update Footprints from Library operation to placed footprints on the live board. Defaults to a non-mutating dry run; apply requires its exact plan revision. Preserves placed-instance state and pad nets while refreshing supported library-owned content. |
| `list_board_footprint_graphics` | List the graphic items inside a placed footprint — silkscreen, fabrication and courtyard artwork — with the UUID needed to edit or delete one. Points are footprint-local (polygon vertices, segment start/end, arc start/mid/end, circle centre and a point on it, rectangle corners). Reads the board KiCad holds, else the saved file (`source` says which; `source: "saved"` always reads the file). Reports `editable`, plus `outlines` and `holes` for polygons. |
| `edit_board_footprint_graphic` | Replace the defining points of, or delete (`delete: true`), one graphic item inside a placed footprint, selected by UUID, without re-placing the part. Live: polygons, segments, arcs and circles in one undo step with readback; a footprint whose pads carry a fabrication property is refused. With the exact board closed in KiCad: the saved file is edited, changing only the item's point clauses or cutting its block, so pad fabrication properties stay; takes `dry_run`/`expected_revision`. Arc-edged polygons, Beziers and grouped items (for delete) are refused rather than flattened. |
| `set_placed_footprint_models` | Inspect, append, replace, or remove one exact indexed 3D-model entry on a placed footprint. Mutations require the latest inspection revision, preserve unrelated entries, and return fresh readback. On a board open in KiCad it updates the footprint in one undo step (`source: "ipc"`) and never rewrites the open board's file. On a board proven closed in KiCad it edits only that footprint's `(model …)` blocks in the saved file with one atomic write (`source: "saved"`); that is the path for a footprint whose pads carry fabrication properties, which the live path refuses. |
| `get_component_pads` | Return live board-space pad positions, layers, and net assignments when KiCAD IPC is reachable; fall back to the saved board only when IPC is unreachable. A pad whose saved net node is present but unreadable reports `null` rather than an empty string. `detail: "connectivity"` returns only each physical pad's number, net, board-space position, rotation, type, UUID and fabrication property plus the footprint's pose, UUID, layer and library ID; `pad_numbers`/`nets` filter on exact values, keep duplicate pad numbers, and list requested values that matched nothing. |
| `get_pad_position` | Return the live board-space position, layers, and net assignment of a specific pad number. |
| `get_component_list` | List footprints with positions, rotations, layers, values, library IDs and UUIDs. `references` limits the answer to exact references and reports unknown and duplicated ones; `source: "saved"` reads the saved file, marked as excluding unsaved editor state (default `live`, no file fallback). |
| `place_component_array` | Place multiple copies of a footprint in a grid or line array via KiCAD IPC. Every copy gets the library footprint's rule areas (keepouts); a library zone KiCad's API cannot create exactly as the library defines it refuses the whole array with `plan_blocked`. |
| `align_components` | Align multiple footprints along a common X or Y axis via KiCAD IPC. |
| `duplicate_component` | Duplicate an existing footprint at a new position via KiCAD IPC. The copy is built from the footprint's library and gets its rule areas (keepouts); a library zone KiCad's API cannot create exactly as the library defines it refuses the copy with `plan_blocked`. |
| `get_board_2d_view` | Render the board with kicad-cli and return a base64 PNG. This is the 3-D render viewed from the top, not a layer plot, and takes no layer selection — use `export_svg` for layer-aware output, and `render_board_3d` (`pcb_export`) for another view, ray-traced quality or a picture written to a file. |

### `pcb_fields` · 4 tools
**Purpose:** Inspect and edit footprint fields and their documentation-layer presentation; set field values in bulk on a live or closed board; set placed pads' fabrication properties on a closed board.
**Source:** [`crates/konnect-core/src/tools/pcb_fields.rs`](crates/konnect-core/src/tools/pcb_fields.rs), [`pcb_fields/values.rs`](crates/konnect-core/src/tools/pcb_fields/values.rs), [`pcb_components/pad_fabrication.rs`](crates/konnect-core/src/tools/pcb_components/pad_fabrication.rs)

| Tool | Description |
|------|-------------|
| `list_footprint_fields` | Inspect live mandatory and custom fields with their text, visibility, layer and board position. |
| `edit_footprint_fields` | Dry-run and revision-bound field changes with post-commit readback and explicit uncertain-state recovery; never renumbers references or writes board files. A footprint whose pads carry a fabrication property (`pad_prop_heatsink`, `pad_prop_bga`, …) is refused with `plan_blocked`, plan and apply, because the live update re-creates its pads without it; on a closed board `set_footprint_field_values` sets its values and `edit_component` `reference_field` its Reference presentation. |
| `set_footprint_field_values` | Set, create or remove field values (MPN, LCSC, Value, any custom property) on many footprints in one call. Live boards are edited over IPC in one commit with readback; a board KiCad provably does not hold (no sibling lock) gets one revision-checked atomic write that changes only the named values (a created field copies the Value property's style, hidden; a removed one is cut). A live batch that would change a footprint whose pads carry a fabrication property (`pad_prop_heatsink`, `pad_prop_bga`, …) is refused whole with `plan_blocked`, plan and apply, because the live update re-creates its pads without it; save and close the board, by hand or by nesting the call in `run_closed_board_edit`, and the file path edits it and keeps every pad clause. Dry run by default; an apply repeats the dry run's `plan_revision`. `edits_file` carries large batches. |
| `set_pad_fabrication_properties` | Set placed pads' fabrication property (`pad_prop_fiducial_glob`, `pad_prop_heatsink`, … or `none`) in the saved board of a board KiCad does not hold. `references` copies each pad's property from its library pad of the same number (the closed-board form of Update Footprint from Library for the clause KiCad 10's typed API cannot carry); `pads` sets named pads. Dry run by default with a per-pad before/after and a revision; apply repeats the revision and writes only each changed `(property …)` clause, read back. |

### `board_analysis` · 8 tools
**Purpose:** Read-only layout adequacy analyses of the saved board, with copper thickness and layer depth from its stackup: zone hygiene, IPC-2152 current capacity, DC IR drop, stitching, decoupling distance, thermal pads, IPC-2221B voltage spacing, net lengths. Each answers with a summary, writes the full result to `output` and render markers to `markers_output`, and cites its method.
**Source:** [`crates/konnect-core/src/tools/board_analysis.rs`](crates/konnect-core/src/tools/board_analysis.rs)

| Tool | Description |
|------|-------------|
| `check_zone_hygiene` | Same-net and cross-net zone overlaps (polygon intersection area, priorities, equal priorities flagged), zones whose outline encloses foreign pads or vias, fill necks and slivers narrower than `sliver_width_mm` (exact narrowest chords), and each fill piece with the same-net pads, vias and tracks it touches (dead pieces). |
| `check_current_capacity` | Per net case (current, peak and pulse; source pads; sink pads, `"all"` or `sink_layers`), a DC solve of the net's tracks, via barrels and meshed fills, then every conductor on the path against IPC-2152 (Figure 5-2 fit): tracks, vias, parallel via sets and pour necks with the current through each; the bottleneck with location and margin, and everything below requirement. Onderdonk fusing for pulses. |
| `analyze_ir_drop` | DC IR drop of a rail from source pads at a voltage to loads (inline, JSON or CSV): voltage and drop at each load, worst drop, source-to-load resistance, current-density hotspots and the rail's fill necks with their current. Sparse SSOR-preconditioned conjugate gradients. |
| `check_stitching_vias` | For a net's pours (default GND): the largest via-free circle per piece, stitch pitch and longest unstitched run along pour and board edges, the vias tying each island to the planes, stitches around focus footprints, each focus-net via's nearest stitch, and a density heat map. |
| `check_decoupling_placement` | For each IC power pin, the nearest same-net capacitor by copper path length (tracks, via barrels, pours), the capacitor's and the IC's ground-pin distance to the nearest ground via, and shared ground vias. |
| `check_thermal_pads` | Exposed/thermal pads (detected or named): vias in the pad with drills, plating, barrel copper and thermal resistance, same-net spreading copper per layer within a radius, and paste windowing, against an optional datasheet record. |
| `check_voltage_spacing` | IPC-2221B Table 6-1 clearance (B1 inner; B2, B3, B4 or A5–A7 outer) for a net-to-voltage map, every closer approach per layer, and optional `.kicad_dru` rules so DRC enforces them. |
| `measure_net_lengths` | Routed length per net (tracks, arcs and the via barrels they use; optional pad to pad), pair skew and group spread against targets. |

### `pcb_routing` · 19 tools
**Purpose:** Traces, vias, copper pours, net classes, differential pairs, and strict Specctra SES import.
**Source:** [`crates/konnect-core/src/tools/pcb_routing.rs`](crates/konnect-core/src/tools/pcb_routing.rs)

| Tool | Description |
|------|-------------|
| `add_net` | Idempotently add a net to a pre-KiCad-10 board's top-level net table (S-expression insert, no IPC required). Existing names return their observed ID without writing. KiCad 10 has no top-level net table, so this fails closed there and points at `route_trace` / `add_via` / `add_copper_pour`, which create a net by naming it on copper. |
| `route_trace` | Route a trace segment between two points on a copper layer via KiCAD IPC. |
| `route_pad_to_pad` | Route a direct trace between two pads of named components (L-bend routing) via IPC. |
| `add_via` | Add a through-hole via at a position and assign it to a net via IPC. |
| `plan_specctra_ses_import` | Strictly validate a Freerouting SES against its revision-bound manifest and the exact live board, returning every planned route item and the preserved locked-track/via inventory without mutation. |
| `apply_specctra_ses` | Preserve the manifest-bound locked straight tracks and through vias, apply a validated SES through KiCad IPC as one undo transaction, verify post-commit IPC read-back, create a separate candidate board, and report direct KiCad DRC evidence (including whether it is clean). |
| `add_copper_pour` | Alias of `add_zone`, kept for compatibility: same arguments, same defaults, same IPC-first behaviour. (Its `min_width` default was 0.25 and is now 0.2, matching `add_zone` and KiCad.) |
| `delete_trace` | Delete one observed trace segment by UUID via KiCad IPC. Refuses non-trace or stale UUIDs before deletion, targets the requested board, and reports the observed preimage only after readback proves the segment is absent. |
| `query_traces` | List trace segments on the board, optionally filtered by net and/or layer. |
| `get_nets_list` | Return all nets defined on the PCB via KiCAD IPC. |
| `modify_trace` | Modify a trace segment by deleting and re-adding it with new parameters. |
| `create_netclass` | Create or update a netclass (including differential-pair width, gap and via gap, written only when given) in the project's `net_settings` (the sibling `.kicad_pro`, where KiCad keeps netclasses since v7). Never touches the board file. An update changes only the settings named; use `get_netclasses` to look, since naming an unknown class here creates it. |
| `get_netclasses` | Read every netclass with its settings, its `netclass_patterns` and the board nets KiCad puts in it, matched by KiCad's rules: explicit `netclass_assignments` plus every pattern fitting the whole name as an anchored regular expression or a wildcard, bus patterns expanded, and a net that fits nothing but reads as a bus taking its members' class (`Net-(U1-A{slash}B)` is a group with the one member `slash`; such nets are listed in `matched_via_bus_members`). Mixed-source: definitions and patterns come from the `.kicad_pro`, the board nets from a live KiCad where one holds the board and from the saved board file otherwise (`board_source` selects that), and `sources` names each. KiCad need not be running. Reports `Default` (marked), any pattern naming a class that does not exist, and patterns that fit no net. |
| `assign_net_to_class` | Assign a net (`net_name`) or many (`net_names`, one write) to an existing netclass via `netclass_patterns` entries in the `.kicad_pro`; reassigning moves the entry. |
| `remove_netclass_patterns` | Remove `netclass_patterns` entries from the `.kicad_pro` by their exact text, optionally only those naming one class. Reports the entries removed, the patterns not found, and the saved board's nets whose classes change (before and after, by `get_netclasses`' rules); `dry_run` writes nothing. Refuses while KiCad holds the board. |
| `add_routing` | Add many tracks and through vias to the open board in one `CreateItems` (one undo step), inline, from `routing_file`, or from `routing_files` (several files merged in order, tracks then vias file by file, and validated and linted as one batch; a bad member is refused naming its file's index and path). Every member is validated and every net resolved in one `GetNets` before anything is sent; `locked` creates the copper locked so later bulk edits and the autorouter leave it alone. |
| `delete_routing` | Delete tracks, arcs and vias from the open board by area, nets, exact `uuids` (or `uuids_file`, e.g. `plan_dogleg_fixes`' `output_fixes`) and kind, every given filter matching; a UUID that is not a track, arc or via of the board refuses the call (`stale_target`, naming it). Locked items kept unless `include_locked`. Dry run by default; apply needs `expected_count` from that dry run and refuses if the selection changed. One undo step; footprints, pads and zones are never touched. |
| `delete_zones` | Delete board zones selected by `names`, `nets`, `layer` or `layers`, and `uuids` (every filter must match), or `all: true` for every copper zone; `kinds` narrows to `copper`, `rule_area`, `teardrop` or `graphical`, and `all` takes a rule area only when `kinds` names it. A zone that belongs to a footprint is never a candidate. Locked zones kept unless `include_locked`. Dry run by default listing uuid, kind, name, net, layers, priority and outline size; apply needs `expected_count`. Live: one undo step, zones proven gone. No live KiCad: the board is proven closed, the zone blocks are cut from the saved file in one atomic write and read back with every other byte unchanged; a zone a group lists is refused. Replacing a zone is `delete_zones` then `add_zone`. |
| `route_differential_pair` | Route a differential pair (two parallel traces with a specified gap). |

### `native_routing` · 20 tools
**Purpose:** Konnect's native autorouter on the saved board file: copper and pad queries with exact geometry, layer renders and tiled renders with plan overlays and markers, a shape lint of the board's copper with exact-checked via-dogleg fix plans, connectivity with island membership, terminal-access audit, plane-via fanout, tap vias for named pads, power-trunk planning with run-length regularization, hand-specified routes checked and written as plans, an exact rule check of one or several routing files, and the whole route pipeline (connectivity, fanout, pin access, global and detailed routing, optimizer, exact check) in-process for one region or as a resumable background job, then the plan applied to the open board with a KIID ledger and KiCad's DRC read back onto it. Every tool but `apply_route_plan` reads the saved board and writes at most a new file; `apply_route_plan` creates copper in the board KiCad holds open and never saves it.
**Source:** [`crates/konnect-core/src/tools/route_native.rs`](crates/konnect-core/src/tools/route_native.rs)

| Tool | Description |
|------|-------------|
| `connectivity_report` | Union-find connectivity of the saved board's copper: per net, the islands its pads fall into and the connections still needed to join them. With `nets`, each named net's islands are also listed: member pads as `REFERENCE.NUMBER`, track, arc, via and zone-piece counts, zone names and extent. Zone pieces with no fill are left out (their outline only bounds copper) and counted. Pads of footprints parked beyond the copper model's range are reported per net under `pads_outside_coordinate_range`. Reads the saved file only. |
| `query_copper` | List the saved board's tracks, arcs, vias, zones and rule areas, filtered by any of: a box (`intersects` or `inside`), nets (names or patterns), copper layers, kinds and locked state. Items carry UUID, net, layer(s), exact geometry (track ends and width; via centre, diameter, drill and layer span; zone name, priority, layers, outline and holes, pad connection, clearance, minimum width and fill state) and lock; `include_fills` adds fill polygons. `counts_only` answers with counts by kind, layer and net; `max_items` bounds the list. Reads the saved file only. |
| `query_pads` | List pads of the saved board by box, nets, footprint references and/or `REFERENCE.NUMBER` names in one call: board-space anchor, rotation, pad type, copper layers, net, drill, bounding box and the exact copper outline (custom-pad primitives transformed to board space). `compact` leaves the outlines out. Pads of footprints parked beyond the copper model's ±1,074 mm are listed too, by identity, net and position with `outside_coordinate_range: true` (a box or `pad_kinds` filter leaves them out). Names that match nothing are refused. Reads the saved file only. |
| `render_board_layers_png` | Draw a window of the saved board to PNG for chosen copper layers: pads with true outlines, tracks, arcs, vias with drills, zone outlines and (optionally) fills, rule areas and the board edge, coloured per net (stable colours; grounds slate, supplies warm), with optional reference, pad-number, net and zone labels and a mm grid. A routing_file (or `overlay_routing_files`, several merged in order and drawn as one plan) and/or a zones file (`add_zones` entries) can be laid over it to review a plan before applying it, and `markers` / `markers_file` ({x, y, label?, kind?}, e.g. `lint_board_geometry`'s `markers_output`) ring points with a ring of fixed pixel size, coloured by kind, and a short label. Returns the PNG path and pixel size; `inline` adds the image as an MCP image item. Reads the saved file only. |
| `render_board_tiles` | Split a window (default the board outline) into a grid of square tiles (`tile_mm`, default 40, overlapping by `overlap_mm`, default 2) and render each like `render_board_layers_png` for the given layers and `px_per_mm` (default 20), with the same overlays (`overlay_routing_files` included) and markers. Writes `tile_rRR_cCC.png` files and an `index.json` (each tile's window, layers and marker count) to a new or empty `output_dir`; `only_tiles_with_markers` skips tiles without one and `max_tiles` caps the run. Replies with paths and the index only, never images. Reads the saved file only. |
| `lint_board_geometry` | Lint the copper already on the saved board: acute bends (also where several tracks meet, on vias and pads), short jogs, hairpins, unsplit T-junctions and collinear vertices as `add_routing`'s lint defines them (no collinear vertex is counted on a via or pad, where the vertex is the connection), plus `via_dogleg` (a chain's last segment into a via shorter than `dogleg_length_mm`, default 1, bent off the longer segment before it; with the via's offset from that segment's axis) and `pad_dogleg` (the same into a pad). Filters: nets, layers, area, locked, kinds; thresholds `jog_length_mm`, `dogleg_length_mm`, `min_bend_angle_deg`. Counts by kind, layer and net, 10 mm hotspots, and each finding with its track and via UUIDs, segment lengths and interior angles; `markers_output` writes every finding as render markers. Reads the saved file only. |
| `plan_dogleg_fixes` | Plan away the saved board's via doglegs. Each chosen via moves to the point where the axis of the dogleg's longer segment meets the axes of every other track on the via (they keep their direction, extended or shortened); the short segment is deleted and the longer one runs straight to the new point. Not fixable, with the reason: axes that do not meet at one point, a point that would bend an octilinear track, a via in a pad, an arc or an off-centre track on the via, a non-through via, and a fix whose new copper adds a violation in the exact check (`check_route_rules`' kernel, against the board without the deleted items, all fixes as one set). Pad doglegs are reported, never fixed. Writes `output_plan` (an `add_routing` routing_file of the new copper) and `output_fixes` (`delete_uuids` and a record per fix). Reads the saved file only. |
| `plan_tap_vias` | For each named pad (any net), one exact-checked through via near it and a stub from the pad on its own layer, so copper on `target_layer` can join the pad. Never via-in-pad on an SMD pad unless `via_in_pad` names it (pads among `pads`, as `REF.NUMBER`): the via then lies wholly inside that pad's copper with no stub, every other check stays, and the site says `via_in_pad: true` (an open via in a pad wicks solder unless it is filled and capped). Sites of different pads clear each other; the via stays out of other nets' islands on every layer it passes and clears other nets' zone fills on the target layer, except in zones named in `carve_zones`, which may lie on any copper layer (a tap via is a through via; a refill cuts an antipad around it there). Each site lists in `carves` the named pours it actually sits in (`NAME@LAYER`), and `carves_by_zone` counts them. `keepouts` (boxes, mm) take no via and no stub. A through-hole pad is its own tap. Writes an add_routing routing_file, checks it with the exact kernel and returns the site positions as trunk waypoints. Reads the saved file only. |
| `plan_trunk` | Plan one net's wide trunk on one copper layer through ordered waypoints, around every other-net obstacle on that layer (pads, vias, tracks, holes and NPTH, zones of other nets, rule areas, the board edge, keep-out boxes, and the copper of `avoid_routing_files`) using the board's clearance rules. Zones named in `carve_zones` are no obstacle (a refill carves them around the trunk; their net's pads, vias and tracks still are), and the reply gives the trunk length over each; each planned waypoint via lists the named pours it sits in (`carves`). Waypoint vias are not held out of other nets' islands on other layers, so `carve_zones` stays a trunk-layer list. Octilinear runs with few bends, no turn sharper than 90 degrees (also across a waypoint), legs starting and ending exactly on the waypoints. With `regularize` (default on), a leg whose fit leaves a straight run shorter than `min_segment_mm` (default 1: a jog, or a short bent run into a waypoint off the search grid) has its run lengths solved again on whole nanometres: still exactly on its waypoints, every run exactly 0, 45 or 90 degrees and at least the minimum, checked exactly; when no such geometry clears, the fit is kept and the leg reports `forced_jog` naming the obstacle. Each run takes the widest width from the preferred (or a per-leg override) down to the minimum that the exact check accepts, narrower within `neck_radius_mm` of a waypoint. Writes the legs that pass the exact check plus a via per waypoint, lints the written plan as `lint_board_geometry` would see it on the board (`lint`: counts by kind, jogs and doglegs included), and reports per leg its `regularization`, `segments`, `shortest_segment_mm` and `segments_under_minimum`, the length, width profile and DC resistance from the stackup copper, and any leg or run that failed. Reads the saved file only. |
| `build_route` | Build one net's route on one copper layer from a polyline you specify and write it as an `add_routing` routing_file; nothing is searched or snapped. The polyline is `vertices` (mm), or `parallel_to`: another route's unbranched chain of tracks (`routing_file`, optional `net`, run along its first listed track) offset sideways by `pitch_mm` to `side` (left or right as drawn), exact on octilinear runs; a pitch that folds a run over on the inner side of a bend is refused. Widths: `width_mm`, or `segment_widths` per segment. `start` / `end` anchor an end on a pad (`pad`: `REF.PAD`), a via by `via_uuid` or a via by `via_at` (saved board or `avoid_routing_files`); the end vertex must lie within 1 micron, and the anchor must be of the net with copper on the layer. Instead, `new_via` (`diameter_mm` / `drill_mm`, default the net class via) places a new through via of the net exactly on the end vertex, written with the tracks, so the route changes layers there and the next `build_route` lands on it with `via_at` and this plan in `avoid_routing_files`; it must meet the tap-via site rules (via floor, clearances, no SMD pad of its net, outside other nets' islands on every layer unless named in `carve_zones`, which it then lists in `carves`). `via_in_pad` (SMD pads of the route's net, `REF.NUMBER`) lets a new via sit inside a named pad when its copper lies wholly inside the pad's; the new via then reports `in_pad` (an open via in a pad wicks solder unless it is filled and capped). A new via is refused where a via of the net already is (use `via_at`) or with `extend_to` on the same end. `carve_zones` without a new via must have copper on the route's layer, whose fill is no obstacle; the reply gives the route length over each. `extend_to` (`start` / `end`: 0, 45 or 90) computes the vertex of the turn that lands exactly on the anchor. Refused, naming the segment or vertex: a segment off 0/45/90 degrees by more than 1 nm (unless `allow_any_angle`), shorter than `min_segment_mm` (default 0.25), an interior angle under `min_bend_angle_deg` (default 90), crossing segments, an anchor mismatch. Then the exact check (`check_route_rules`' kernel) against the saved board plus `avoid_routing_files` (and the `parallel_to` file) and the board lint of the route (`lint`); board tracks the route repeats exactly are set aside for both and counted, so a hand route already on the board can be rebuilt. `replaces` / `replaces_file` (UUIDs; a file in `delete_routing`'s `uuids_file` shapes) name board tracks, arcs and vias the route replaces: both run on the board without them, a UUID that is not one is refused naming it, an anchor on a replaced via is refused, and the UUIDs are written beside the plan as `<stem>.replaces.json` (`delete_uuids`, for `delete_routing`'s `uuids_file`). The file is written only when the check is clean. Reads the saved file only. |
| `audit_terminal_access` | For each pad of the named footprints, which copper layers can leave it legally (outside its courtyard) under the board's rules. Pads with no exit are listed with the reason. Reads the saved file only. |
| `plan_plane_vias` | Plan one exact-checked via (and stub) per plane-net pad that is not yet joined to its plane, and write them as an add_routing routing_file. A net that pours on several layers has one target plane: the one named by `plane_layer` / `plane_zone`, else its inner layer with the most filled copper, else its larger outer pour; `planes` says which each net got and why. A pad is joined when copper ties it to the target plane. A via lies inside the target plane (the net's pours on other layers take a through via as it comes) and outside other nets' islands on every layer, except the islands of zones named in `carve_zones` (any copper layer; `carving_sites` lists each via that sits in one, as `NAME@LAYER`). Nothing is written to the board; apply the file with add_routing (locked: true keeps them from later rip-up). Reads the saved file only, with its saved zone fills. |
| `check_route_rules` | Check the copper in a routing_file (or `routing_files`, merged in order and checked as one batch, so also against each other; a bad file or member is refused naming its index and path, and each violation's routed side carries its `file` and `member`) against the saved board and itself with the router's exact kernel: clearance, hole clearance, hole-to-hole, edge clearance, keepouts, track width and via size, using the project's rules. Zone fills are left to KiCad's refill; only the interim checker treats them as copper (`zones_are_obstacles`), never those named in `carve_zones`. Board tracks, arcs and vias named in `replaces` / `replaces_file` are checked as deleted (the board once `delete_routing` has removed them), and a board side of a violation carries a `label`. Reports whether the authoritative S7 checker ran or the optimizer's interim exact checker stood in. KiCad's DRC stays the final authority. |
| `route_native_region` | Run the native pipeline on one region of the saved board in this process (at most 60 mm a side) and write the result as an add_routing routing_file: route (or take existing copper), optimize with exact checks, check, plan. `unrouted` lists the connections still open with the plan applied (what KiCad's DRC will report unconnected): each with its net, the closest pads of the two parts it would join (reference, pad number, position, layers) and the reason, at most `max_listed` (default 50) of them; `total` and `by_reason` cover all. The result carries `plan_lint` (and `fanout_plan_lint`): the strict geometry lint apply_route_plan will run on the written file, among the saved board's tracks, with `passes_strict`, the total, counts by kind and at most 50 defects, each with its plan track indices. Copper that fails it stays in the plan and `warnings` says so; `lint_repair` reports the repair of nets the optimizer's guard put back as routed. track_widths draws named nets, or single connections named by two pads, at a width of their own instead of the net class width; the report lists each as an override of its class. `rip_up` as for start_native_route_job. Use start_native_route_job for a whole board. Native routing leaves a net that owns a copper zone to its plane: it gets fanout vias, no tracks (`plane_nets_as_tracks` opts a net in), and `plane_nets` lists per net the pads the plane joins, the pads the fanout joined, the pads still needing a via or a track and the connections left unrouted. A saved fill is an obstacle to other nets unless its zone is declared crossable (`carve_zones`, `carve_zone_nets`) because a refill will carve it; `refill` then names the zones the plan crosses, and such a plan shorts to their saved fill until the zones are refilled: refill before DRC or fabrication. `warnings` holds what must not be missed: a plane net with no fill in the saved file, plane pads or plane pieces left unconnected, a plan that depends on a refill. |
| `start_native_route_job` | Start the native pipeline on the saved board in a separate Konnect runner process that outlives this session; several jobs (one per output_plan) run at once. State lives in `<output_plan>.konnect-native-job/` (status, progress, checkpoint, report). `report.json` holds `unrouted.connections`, every connection the finished run leaves open by pad and reason, and `unrouted.route_failures`, the route stage's failed tasks as it saw them. Follow with get_native_route_job; end early with stop_native_route_job; resume continues a stopped or lost job from its checkpoint. Plane nets and crossable zones (`carve_zones`, `carve_zone_nets`, `plane_nets_as_tracks`) work as in route_native_region; the finished job's report carries `plane_nets`, `refill` and `warnings`. track_widths draws named nets, or single connections named by two pads, at a width of their own instead of the net class width; the report lists each as an override of its class. Native routing ends with a rip-up and retry stage for connections other copper fences in (`rip_up`): the blocking nets are ripped whole, the stuck connection is routed first and those nets again, and a try is kept only when fewer connections are open after it. `own` (default) rips only copper this run routed; `unlocked` also the saved board's unlocked tracks, arcs and vias (never locked copper, pads, zones or nets with a zone), listed in the report's `rip_up.ripped` and written to `<output_plan stem>.replaces.json` for apply_route_plan's `replaces_file`; `none` skips the stage. The report's `rip_up` gives the rounds, every try, what was ripped and routed again, and each connection still open with what blocks it. A connection whose way is across another net's saved zone fill gets no try (zones are never ripped): it is reported with `zone_fill`; declare the zone crossable when it will be refilled. While the stage runs, `progress.jsonl` gets `rip_up` events (`start`, `probe`, `attempt`, `attempt_done`, `stopped`) and the job's `stage` reads `rip_up`. |
| `get_native_route_job` | Report a job started by start_native_route_job: state (RUNNING, COMPLETED, STOPPED_ON_REQUEST, STOPPED_AT_TIME_LIMIT, STAGE_UNAVAILABLE, FAILED, or RUNNER_LOST), the current stage, the report when finished (with `plane_nets`, `refill` and `warnings`: read `warnings` first), and whether the plan and a checkpoint exist. `report.unrouted` lists the connections still open with the plan applied (what KiCad's DRC will report unconnected): each with its net, the closest pads of the two parts it would join (reference, pad number, position, layers) and the reason: a route-stage failure (`no_access` with the terminal that has no open grid node, `no_corridor`, `no_pin`, `unreachable`, `budget_exhausted`, `exact_check_rejected`, `congestion` with the connections it lost to, `off_reference`) when the stage failed exactly that pad pair, `net_not_joined` with the net's failed tasks when it failed other pairs of the net, or `cleared`, `excluded_by_policy`, `left_to_plane` (a plane net's connection left to its plane, accounted for under `plane_nets`: not a failure), `outside_scope`, `not_routed`, `unexplained`. A connection the rip-up stage left open also carries `blocked_by`, that stage's blockers for the same pad pair (net, why it was not ripped, board item UUIDs). `stage` reads `rip_up` while that stage of the route runs. `reasons` explains each one present. At most `max_listed` (default 50) are listed; `total` and `by_reason` cover all, and `full_list` is the `report.json` that holds every one. `report.stages` keeps the route stage's `failed` counts. The report's `plan_lint` (and `fanout_plan_lint`) says whether the written plan passes apply_route_plan's strict geometry lint, judged among the saved board's tracks as the apply judges it among the open board's: `passes_strict`, the total, counts by kind and at most 50 defects with their plan track indices; `report.json` in the job directory lists them all. Copper that fails it stays in the plan and `warnings` says so; `lint_repair` reports the repair of nets the optimizer's guard put back as routed. Reads the job directory only. |
| `stop_native_route_job` | Ask a job started by start_native_route_job to stop at its next stage boundary; its checkpoint is kept for resume. A route stage in its rip-up and retry ends that at its next probe or try, with what it has kept. Waits up to wait_seconds and reports the job. |
| `apply_route_plan` | Create a routing_file's tracks and vias in the open board, however many there are: members, net names and (strict) the geometry lint are checked before anything is written, then net-whole `CreateItems` chunks of at most 20,000 items. The lint judges the plan's tracks as they will sit among the open board's own tracks of the same nets (without those `replaces_file` names), at the limits the native router accepts its own copper by (bends of 90 degrees or more, 0.25 mm jogs): a plan bend where a board track also ends is a junction, not the bend of a jog or hairpin, and only shapes made of the plan's own tracks count (a junction between a plan track and a board track is lint_board_geometry's to report). A strict refusal lists every defect under `geometry` (kind, net, layer, x, y and the tracks involved by their index in the file's `tracks` array, with their ends; at most `max_listed`, default 50, with `total` and `by_kind`) and the remedy, and says that nothing was created (nothing deleted or created, with `replaces_file`). It needs no open board: when none is reached the plan is judged among the tracks of the saved board file, and the refusal says so. With `replaces_file` (a `rip_up: unlocked` job's `<output_plan stem>.replaces.json`) the board tracks, arcs and vias it names are deleted first, exactly those, and listed in `replaced`; the call is refused with nothing touched when one is gone from the open board or locked. Writes a ledger of the KIID KiCad gave each plan item; a failure part-way reports the chunks already created. Does not save, refill or run DRC. |
| `check_reference_plane` | After the final refill: check that every track of a class (or of named nets) on the given layers lies over one filled piece of a reference plane, its copper edge at least margin_mm inside the fill as saved. The stretch of a track inside its own via's antipad is not held to the plane. Lists each track that leaves the plane, and whether some of it has no plane copper under its centre line. Reads the saved file only. |
| `map_route_plan_drc` | Read a KiCad DRC report (run_drc's output file) back onto a plan applied with apply_route_plan, through the ledger: which findings touch the plan, by rule, and the plan nets an error involves. Reads files only. |

### `placement` · 7 tools
**Purpose:** Placement quality and automation — score, plan decoupling rows, plan BGA fanouts; every plan reports its own before/after score.
**Source:** [`crates/konnect-core/src/tools/placement.rs`](crates/konnect-core/src/tools/placement.rs)

| Tool | Description |
|------|-------------|
| `score_placement` | Score the placement 0-100 with named deductions (courtyard overlaps, off-board parts, connector edge distance, decoupling distance). Hard failures decide the verdict regardless of the numeric score; a missing outline blocks a pass rather than passing silently. Off-board and connector-edge checks only count against a provably axis-aligned rectangular outline; any other Edge.Cuts shape (concave, notched, rounded, rotated, multi-boundary) skips them and gets the `outline_unproven` verdict instead of a pass, reported in `outline_shape` (`rectangular` / `unproven` / `missing`) and `outline_unproven`. A decoupling deduction requires the capacitor and IC to share a non-ground net with bounded fanout; `decoupling_associations` reports the qualifying evidence and `unproven_decoupling_caps` explains capacitors that cannot be associated conservatively. A cap sitting on a connector's own pins for cable filtering is judged against that connector instead of the nearest IC, and every such waiver is listed in `interface_filter_caps` — evidence that the check ran and was answered, not a separate score. |
| `place_decoupling_caps` | Plan (dry-run default) or apply a row of decoupling caps beside an IC, from `capacitor_references` the caller supplies — never discovered by shared nets, since GND alone pairs a cap with nearly every IC on the board. Reports a blocked plan status naming why it can't apply (a target outside the board outline, or no score improvement) before anything is written. |
| `plan_bga_fanout` | Plan a BGA fanout with the pitch detected from the pad grid: dogbone or inline vias for inner pads, stub traces, conservative via sizes. Apply executes the whole plan as one KiCad undo commit over live IPC. |
| `auto_place_from_schematic` | **Deprecated:** diagnostic planning only. It can return a deterministic net-clustered starting plan and before/after scores, but autonomous whole-board mutation is retired. `dry_run: false` returns structured `plan_blocked` without writing; apply bounded, explicit `move_component` operations instead. |
| `refine_placement_force_directed` | **Deprecated:** diagnostic deterministic spring embedder, not a recommended bulk-placement workflow. Dry-run reports applicability and displacement; non-converged, non-improving (including score ties), hard-fail, off-board, unbounded, or over-limit plans cannot apply. A board outline that is not provably rectangular is refused with `plan_blocked` before any plan is made. Use explicit moves for justified score-neutral changes. |
| `set_reference_field_presentations` | Set many placed footprints' Reference-field position, angle, width, height, stroke and visibility (`visible: false` hides a designator) in one call: one dry run and one apply for the whole batch, and one unknown, duplicate or malformed member refuses all of it. Closed board: one atomic write to the saved file in which only each field's `(at …)`, `(hide …)`, `(size …)` and `(thickness …)` change; UUID, text, layer, mirror, pads, nets and models stay byte for byte; apply needs the dry run's revision and re-proves the board closed and unlocked. Board open in KiCad: the changed footprints are updated in one commit (one undo step) and read back, unsaved; a batch that would change a footprint whose pads carry a fabrication property is refused whole, because a live footprint update drops it — close the board for those. `fields_file` supplies the fields as a JSON file and `report_file` writes the full report to disk, so a whole board can be read or relabelled without megabytes of inline JSON; a dry run naming only references reads every field's presentation. |
| `plan_reference_designator_placement` | Plan where reference designators can sit clear of everything, from the saved board; writes nothing. For each footprint it tries the designator beside the courtyard on each side (`positions`, default top, bottom, left, right), at each text angle (`angles_deg`, default 0 then 90), centred on that side and then flush with either end, `clearance_mm` (default 0.15) away, and takes the first candidate whose text box touches no pad on that face, no other courtyard, no other visible silkscreen text (designators placed earlier in the plan included), no footprint silkscreen artwork and not the board edge (`edge_clearance_mm`, default 0.3). A designator with no clear candidate is hidden (`hidden: no clear position`), or left where it is with `allow_hide: false`; a visible one that touches nothing where it is stays (`keep_clear_existing`). Deterministic: footprints are planned in natural reference order. Each row reports the action (`placed`, `kept`, `hidden`, `unplaced`), the chosen side and board coordinates, and why each earlier candidate was rejected; `fields` (or `plan_file`) is the request `set_reference_field_presentations` applies in one dry run and one apply. `references`, `side`, `text_size_mm`, `text_stroke_mm` and `include_hidden` bound and shape the plan. The text box is an estimate of KiCad's stroke-font ink: check the applied board with KiCad DRC. |

---

### `pcb_export` · 15 tools
**Purpose:** Gerber, PDF, SVG, 3D model, 3D render from any view (ray-traced PNG/JPEG), BOM, revision-bound Specctra DSN, pick-and-place, DRC, DXF/GenCAD/IPC-2581/ODB++.
**Source:** [`crates/konnect-core/src/tools/pcb_export.rs`](crates/konnect-core/src/tools/pcb_export.rs); `render_board_3d` in [`crates/konnect-core/src/tools/board_render_3d.rs`](crates/konnect-core/src/tools/board_render_3d.rs)

| Tool | Description |
|------|-------------|
| `export_gerber` | Export Gerber production files for all copper/mask layers using kicad-cli. |
| `export_pdf` | Export selected PCB layers to one PDF file using kicad-cli, optionally in black and white. |
| `export_svg` | Export selected PCB layers to one SVG file using kicad-cli, optionally in black and white. |
| `export_3d` | Export the PCB as a 3D model using kicad-cli, with explicit control over unspecified footprint models. |
| `render_board_3d` | Render the saved board in 3D with `kicad-cli pcb render` from any view: `side` or a free `rotate_degrees`, `perspective`, `zoom`, `pan`, `pivot_cm`; `quality` (`basic`, `high` for the full ray-tracing effects, `user`, `job_settings`), `floor`, `background`, `preset`, `use_board_stackup_colors`, the four lights and the side-light elevation, `define_vars` and `variant`. Writes a PNG or JPEG to `output` (up to 8192 px a side) and answers with the path, the pixel size read back from the file and the options passed to kicad-cli; without `output` the picture is rendered in a temporary directory and returned inline (up to 4000 px a side). `timeout_seconds` (default 1800) bounds kicad-cli; a timeout or a kicad-cli error is a tool error carrying kicad-cli's message. |
| `export_bom` | Generate KiCad 10's CSV Bill of Materials from schematic fields. |
| `export_netlist` | Export the PCB netlist in KiCAD or IPC-D-356 format. |
| `export_specctra_dsn` | Export a deterministic, revision-bound Specctra DSN plus reverse manifest from a supported live KiCad board. The Rust exporter is the default. On KiCad 10, explicitly set `native_bridge_mode` to `prefer` or `require` for the optional authenticated ActionPlugin native exporter. Preserves locked straight tracks and through vias as fixed wiring; refuses unlocked routing, arcs, unsupported geometry, or incomplete rules. |
| `export_position_file` | Generate a component placement (pick-and-place) position file for SMT assembly. |
| `export_dxf` | Export the PCB to DXF, one file per requested layer, using kicad-cli. `layers` is required — there is no all-layers default. For mechanical CAD interchange. |
| `export_gencad` | Export the PCB in GenCAD format using kicad-cli. |
| `export_ipc2581` | Export the PCB in IPC-2581 format using kicad-cli — a unified fab/assembly/test data format. |
| `export_odb` | Export the PCB in ODB++ format using kicad-cli — a unified fabrication data format. |
| `refill_zones` | Refill every copper pour zone over KiCad IPC. Per-zone selection is not available; requires a running KiCad with the board open. |
| `get_drc_violations` | Run the Design Rule Check and return a list of violations. Each violation item names what owns it — `owner.kind` `board` or `footprint` (with the reference), plus `item_kind`, `layer`, and `ownership_status` — resolved by exact UUID against the board that was checked. |

---

## Library

### `library` · 18 tools
**Purpose:** Search, register, and author symbol and footprint libraries — create symbols and footprints, edit pads, graphics, metadata and 3D models.
**Source:** [`crates/konnect-core/src/tools/library.rs`](crates/konnect-core/src/tools/library.rs)

| Tool | Description |
|------|-------------|
| `create_footprint` | Create a new footprint (`.kicad_mod`) from pad layouts, including round drills or `{shape: "oval", width, height}` slots in pad-local millimetres. |
| `edit_footprint_pad` | Atomically edit or renumber matching pads, including valid circle/rect/oval/roundrect shape transitions, independent dimensions, round/oval drills (existing offsets preserved), and the pad's zone connection override. |
| `set_footprint_graphics` | Atomically append, replace, or delete line, arc, rectangle, circle, and polygon primitives on one footprint layer. Replacement/deletion preserves unrelated source and rejects graphics referenced by a group. |
| `set_footprint_metadata` | Atomically replace a footprint description, tags, or supported attributes while preserving unrelated source. Empty tags or attributes remove their block. |
| `set_footprint_models` | Atomically append, replace, or delete one or more top-level 3D model blocks with optional offset, scale, and rotation transforms. |
| `register_footprint_library` | Register a local footprint library directory in the KiCAD global or project library table. Set `replace_existing` to update a stale URI in place while preserving entry metadata. |
| `list_footprint_libraries` | List all registered footprint libraries (global and/or project). |
| `create_symbol` | Create a new KiCAD schematic symbol and append it to a `.kicad_sym` library. |
| `delete_symbol` | Delete a symbol definition from a `.kicad_sym` library. |
| `edit_symbol` | Edit a symbol in a `.kicad_sym` library in place: per unit, move pins (position, orientation, length), rename their names and numbers, change their electrical types, and resize body rectangles, keeping every other property, field and graphic byte for byte. The whole request is checked before anything is written, and the file is read back. |
| `list_symbols_in_library` | List all symbol names defined in a `.kicad_sym` library file. |
| `register_symbol_library` | Register a `.kicad_sym` library file in the KiCAD global or project symbol table. Reports `inserted`/`unchanged`/`updated`; set `replace_existing` to update a stale URI in place while preserving entry metadata. |
| `list_symbol_libraries` | List all registered symbol libraries (global and/or project). |
| `search_symbols` | Search for symbols across all registered libraries by name or keyword. |
| `list_library_footprints` | List all footprints in a specific registered library (`.pretty` directory). |
| `get_footprint_info` | Return footprint information. Set `include_pads` for saved pad positions, sizes, rotations, layers and round/oval drill dimensions/offsets; duplicate numbers remain separate. Set `include_graphics` (and optionally `graphics_layer`) for supported top-level primitives. |
| `search_footprints` | Search for footprints across all registered libraries by name or keyword. |
| `get_symbol_info` | Return detailed information about a schematic symbol: pins, properties, description. |

---

## Integration

### `integration` · 12 tools
**Purpose:** JLCPCB parts database, local Freerouting MCP routing, datasheet URLs.
**Source:** [`crates/konnect-core/src/tools/integration.rs`](crates/konnect-core/src/tools/integration.rs)

| Tool | Description |
|------|-------------|
| `download_jlcpcb_database` | Download or update the local JLCPCB parts database cache (SQLite). |
| `search_jlcpcb_parts` | Search the local JLCPCB database by keyword, value, or category. The query is split on whitespace; a part matches only if every word appears, in any order, in its LCSC number, MPN, package, manufacturer or description (case-insensitive, `%` and `_` literal). Each result names its part number as `lcsc_id` (also under the legacy key `lcsc`). |
| `get_jlcpcb_part` | Retrieve full details for a single JLCPCB part by LCSC part number: `lcsc_id`, or its alias `lcsc`, as a search result carries it. The part has the same keys as a search result. |
| `suggest_jlcpcb_alternatives` | Suggest JLCPCB-stocked parts with the same value in the package a KiCad footprint maps to. Excludes parts below a stock floor and ranks Basic, then Preferred, then Extended parts, then known price and stock; the response states the LCSC package names matched, the ranking and what was excluded. |
| `get_jlcpcb_database_stats` | Statistics about the local JLCPCB cache: part count, last updated, file size. |
| `enrich_datasheets` | Fetch and cache datasheet URLs for all components in a schematic (LCSC API). |
| `get_datasheet_url` | Retrieve the datasheet URL for a component by MPN or LCSC ID — from the local JLCPCB catalog first, falling back to the LCSC API. `lcsc` is accepted as an alias of `lcsc_id`. |
| `check_freerouting` | Locate a Freerouting installation, including KiCad PCM plugin directories, then report `engine_found`, `native_mcp_available`, and `bridge_available` as separate observed facts. |
| `route_specctra_dsn` | Route a DSN through the discovered local Freerouting JAR's native headless MCP server and create a new SES without cloud upload or replacement. The owned unauthenticated service is loopback-only; its child is reaped on every exit path. Job settings (`max_passes`, `optimizer_enabled`, `fanout_enabled`) are proven applied from Freerouting's answer; progress notifications report the job while it runs; Konnect enforces the time limit and keeps the board routed so far (`partial: true`). |
| `start_specctra_route_job` | Start a long Freerouting run that outlives the MCP session. A `konnect freerouting-runner` process, started outside the client's process tree (on Windows, broken away from the client's job object), owns Freerouting, keeps `<ses>.konnect-job/status.json` current, saves `checkpoint.ses` at an interval, and writes the SES when the job completes, times out (`partial: true`) or is stopped. Returns once Freerouting has the job running with its settings proven applied. |
| `get_specctra_route_job` | Report a run started by `start_specctra_route_job` from its job directory: state (`RUNNER_LOST` when the heartbeat stops), Freerouting's pass and output figures, the latest checkpoint and whether the SES exists. Works from any session. |
| `stop_specctra_route_job` | Ask a running job to stop; the runner ends it at its next poll and writes the board routed so far (`partial: true`). |

Migration from the former `autoroute` tool: use `export_specctra_dsn`,
`route_specctra_dsn` (or, for a run of hours, `start_specctra_route_job` and
`get_specctra_route_job`), then `plan_specctra_ses_import` / `apply_specctra_ses`.
Konnect delegates routing to Freerouting's native MCP server instead of duplicating
the router or relying on the KiCad ActionPlugin workflow.

---

## Verification

### `verification` · 15 tools
**Purpose:** DRC, design rules, layer constraints, conditional custom rules, clearance checks, KiCAD UI control. ERC lives in `sch_export` (`run_erc`), not here.
**Source:** [`crates/konnect-core/src/tools/verification.rs`](crates/konnect-core/src/tools/verification.rs)

| Tool | Description |
|------|-------------|
| `run_drc` | Run KiCad's complete configured DRC ruleset — schematic parity included when the board's project has a root schematic to compare against, reported as unchecked (`null`, with a diagnostic quoting KiCad) when KiCad says it could not fetch one — and return structured violation results. Each violation item names what owns it — `owner.kind` `board` or `footprint` (with the reference), plus `item_kind`, `layer`, and `ownership_status` — so an `Edge.Cuts` hit on a footprint's own cutout is distinguishable from one on the board outline. |
| `set_design_rules` | Set board-level design rules (clearance, trace width, via size and drill, via annular ring, copper-to-edge clearance, hole-to-hole) in the sibling `.kicad_pro` project file. These are KiCad's absolute floors. The board file is not modified. |
| `get_design_rules` | Return the current design rule constraints, annular ring and copper-to-edge clearance included, from the sibling `.kicad_pro` project file. |
| `set_predefined_sizes` | Write the PCB editor Pre-defined Sizes list (track widths and via pad/drill pairs) into the sibling `.kicad_pro`. These fill the Track/Via dropdowns; they are not DRC limits. |
| `get_predefined_sizes` | Return the Pre-defined Sizes list from the sibling `.kicad_pro`, including the 0 / 0,0 netclass sentinel. |
| `check_kicad_ui` | Check whether the KiCad GUI is running and whether IPC responds within the requested bounded timeout; when it does not, `ipc_failure` names why. |
| `launch_kicad_ui` | Launch the KiCAD GUI application (the project manager) and optionally open a project file. It does not open the PCB editor; `open_board_editor` does. |
| `run_closed_board_edit` | Run one closed-board tool on a board KiCad has open: save through IPC, ask the standalone PCB editor to close as its close button does, wait for it to exit and release KiCad's lock, run `tool` with `arguments` through the normal dispatch (it must still prove the board closed itself), start the standalone PCB editor on the board again and wait until it answers. Returns every step with timings and the nested tool's result. `tool` must have a closed-board file path (board access closed-only, live-preferred with fallback, or apply-mode dependent). Board not open: the tool is just run. Never forces: an editor that does not close (a prompt), a failed save or an unsettled KiCad stops with nothing edited; a failing nested tool still gets the editor reopened; a failed reopen leaves the edit standing. Refuses when the PCB editor is a window of the project manager. `reopen`: `if_was_open` (default), `always`, `never`. Tested on Windows; Linux (`wmctrl`) and macOS (`osascript`) window handling untested. |
| `open_board_editor` | Open a board in KiCad's standalone PCB editor and wait until it answers over IPC. If a reachable KiCad already holds the board nothing is started (`already_open`); otherwise the PCB editor of the configured KiCad installation is started on the board file and the result carries its process id and IPC endpoint (`opened`). Refuses, starting nothing, when KiCad's lock for the board is present although no reachable KiCad holds it. |
| `close_board_editor` | Close the standalone PCB editor this server started on a board (with `open_board_editor`, or by `run_closed_board_edit`'s reopen): save through IPC unless `save` is false, ask the editor to close as its close button does, wait for its process to exit and KiCad's lock to go. After `closed`, closed-board tools accept the board in the same session. Refuses for an editor this server did not start; the user closes that one. Never forces a close, and on macOS refuses while another standalone PCB editor is running, because the quit request there cannot be addressed to one process. |
| `copy_routing_pattern` | Copy a routing pattern (traces and vias) from one region of the board to another. |
| `set_layer_constraints` | Set per-layer design constraints (min trace width, clearance) as named rules in the sibling `.kicad_dru` custom-rules file. |
| `set_custom_rule` | Create, replace or remove one named rule in the sibling `.kicad_dru`: optional KiCad condition expression, optional layer (`outer`, `inner` or a layer name) and numeric min/opt/max constraints in mm. Checks the rule's shape; `run_drc` afterwards makes KiCad parse the condition. Use with `set_design_rules` for an exception below a board floor, such as small vias under one BGA. |
| `get_custom_rules` | Read the sibling `.kicad_dru`: whether it exists, its version and every named rule's full text, in file order. Read-only. |
| `check_clearance` | Measure footprint spacing from the live KiCad board when open, otherwise the saved file. `mode: "anchor"` (default) preserves placement-origin distance and its deprecated `distance_mm` alias. `mode: "courtyard"` measures transformed authored-courtyard bbox edge distance, reports overlap, and refuses absent/unreadable courtyards or opposite-side comparisons. Neither mode measures copper clearance; use `run_drc` for that. |

---

## Configuration

### `config` · 7 tools
**Purpose:** User preferences, project rules, design rules, fab constraints. **Call `load_user_config` at session start.**
**Source:** [`crates/konnect-core/src/tools/config.rs`](crates/konnect-core/src/tools/config.rs)

| Tool | Description |
|------|-------------|
| `load_user_config` | Load the user's global Konnect preferences (manufacturers, fab constraints, default passives, design rules). Call at session start. `source` says file or defaults; a file that exists but cannot be parsed or read is refused (`invalid_configuration`), never replaced by defaults. |
| `save_user_config` | Update a user preference using dot-notation, e.g. `fab_constraints.fab_house`. Keeps every other key, reports the file as read back, and refuses to write over a file it could not read. |
| `load_project_config` | Load project-specific config from `<project_dir>/.konnect/project.json`. Project overrides user. `source` says file or defaults; an unusable file is refused. |
| `save_project_config` | Save a project-specific rule or override (same dot-notation and the same refusals as `save_user_config`). |
| `get_effective_config` | Return the merged config (user defaults + project overrides) with `sources` for each half. The config Claude should use for design decisions; refuses rather than merge defaults in place of a file that cannot be used. |
| `add_design_rule` | Add a natural-language design rule Claude should follow. Examples: "Always use 100nF X7R for MCU decoupling within 3mm of power pin". |
| `list_design_rules` | List all active design rules (user-level + project-level). |

---

## Design Review

### `design_review` · 6 tools
**Purpose:** AI-powered design audits: decoupling, connections, power rails, DFM, BOM health.
**Source:** [`crates/konnect-core/src/tools/design_review.rs`](crates/konnect-core/src/tools/design_review.rs)

| Tool | Description |
|------|-------------|
| `audit_decoupling` | Audit schematic connectivity between IC power nets and decoupling capacitors; does not measure PCB placement distance. Defaults to one file; `schematic_scope: hierarchy` covers every reachable sheet instance. |
| `audit_connections` | Check for common connection mistakes: missing pull-ups on I2C/reset, missing series resistors on LEDs, floating inputs, shorted outputs. Defaults to one file; `schematic_scope: hierarchy` covers every reachable sheet instance. |
| `audit_power_rails` | Check power rail integrity: missing bulk capacitance, no test points, missing regulator output caps. Defaults to one file; `schematic_scope: hierarchy` covers every reachable sheet instance. |
| `audit_manufacturing` | DFM checks for the configured fab house: component spacing, silkscreen overlap, via-in-pad, acid traps, board-outline issues. Also reports a footprint's own zone (the keepout under a connector or antenna) left away from its footprint, which KiCad's DRC does not: kind `misplaced_footprint_zone`, naming the footprint, the zone, where it is and where it belongs. |
| `run_design_review` | Run all available audit checks across every reachable schematic sheet and produce a consolidated report with status, coverage, and diagnostics. Returns `INCOMPLETE` rather than approval when coverage is partial or failed. |
| `check_bom_health` | Analyze the BOM for supply-chain risks: parts with no MPN, lifecycle warnings, low stock, unavailable from preferred distributors. Defaults to one file; `schematic_scope: hierarchy` covers every reachable sheet instance. |

---

## Templates

### `templates` · 4 tools
**Purpose:** Reference circuit library — USB-C, LDO, buck converter, STM32, I2C, LED — verified component values.
**Source:** [`crates/konnect-core/src/tools/templates.rs`](crates/konnect-core/src/tools/templates.rs)

| Tool | Description |
|------|-------------|
| `search_templates` | Search the reference circuit template library. Returns matches for common subcircuits; templates have verified component values. |
| `get_template` | Get full details for a template: components, connections, design notes. Use the template ID from `search_templates`. |
| `apply_template` | Instantiate a template into the current schematic. Places all components and wires per the connection map; `net_mappings` re-binds template nets to project nets. |
| `list_template_categories` | List all available template categories and the number of templates in each. |

**Built-in templates** (loaded by `load_all_templates` in `templates.rs`):
`usb_c_5v_sink`, `ldo_3v3`, `stm32_minimal`, `i2c_pullups`, `led_indicator`, `buck_converter`.

---

## Manufacturing

### `manufacturing` · 3 tools
**Purpose:** Design-to-fab pipeline: export Gerber+BOM+positions package, validate for fab house, estimate cost.
**Source:** [`crates/konnect-core/src/tools/manufacturing.rs`](crates/konnect-core/src/tools/manufacturing.rs)

| Tool | Description |
|------|-------------|
| `export_manufacturing_package` | Generate Gerbers, drill, fab-house BOM, and pick-and-place. JLCPCB assembly requires the exact board open with IPC enabled: native pad-box midpoints and board exports share a stable live snapshot, then versioned CPL corrections apply. Geometry and correction evidence remain separate; Component Placements preview is required. |
| `validate_for_manufacturing` | Board pre-flight before ordering: checks outline, design rules, footprints, routing evidence, and complete DRC results. |
| `estimate_cost` | Estimate total manufacturing cost from board dimensions, layers, and footprint count, with an itemized breakdown. |

---

## Appendix: Structural observations

### Is the structure intelligent?

**Yes — the split holds up.** A few observations worth tracking as the tool surface grows:

1. **Categories mirror the KiCAD editor boundaries** — Schematic (`sch_*`), PCB (`pcb_*`), plus library/integration/verification/review/templates/manufacturing as cross-cutting concerns. A new tool's home is usually obvious.

2. **Batch tools are split across two places**:
   - `sch_batch` holds top-level batch primitives (`batch_connect_to_net`, `batch_delete`, `bulk_move_schematic_components`, etc.) plus validation
   - `sch_wiring` / `sch_components` also contain `batch_*` tools (`batch_add_wire`, `batch_delete_no_connect`, `batch_rotate_labels`, `batch_get_schematic_pin_locations`, `batch_delete_schematic_components`, `batch_edit_schematic_components`)
   The split is defensible (tight-scope batches live with their domain; cross-domain batches live in `sch_batch`) but worth a one-paragraph convention note in DEV.md so future additions land consistently.

3. **Cross-toolset cleanups** (historical notes):
   - `search_footprints` and `get_symbol_info` were originally in `verification`; moved to `library` where they belong semantically. Users who were loading `verification` for these will be auto-redirected by the smart "tool not loaded" error.
   - `get_drc_violations` (`pcb_export`) and `run_drc` (`verification`) run the same kicad-cli check. Their tool descriptions now cross-reference each other and steer the LLM toward `run_drc` for interactive use (cleaner summary with error/warning counts) and `get_drc_violations` for bundling into a build package.
     Both go through `tools::drc` for explicit `sync_live_board` / `refill_zones` ordering and source evidence, then `cli::run_drc` for parsing and item ownership. See [DRC synchronization](docs/DRC_SYNCHRONIZATION.md). Default calls remain saved-file checks; standalone refill waits for completion but does not save.

### Implementation notes

- The `tool!(name, description, input_schema, handler)` macro lives in `crates/konnect-core/src/tools/mod.rs` and produces a `ToolDef` inserted into each toolset's `tools()` vec.
- Dispatch: `router::registry::tools_for(name)` maps each toolset string to its `tools::<mod>::tools()` vec; `handler.rs` looks up `tools/call` in the currently-loaded toolsets. If the tool exists but its toolset isn't loaded, the error names the owning toolset for single-hop recovery (`router::ToolRouter::find_toolset_for_tool`).
- Some schematic handlers are mid-migration from raw `konnect-sexp` to the typed `konnect-schematic-editor` model (Phase 2 Waves 1–4). Tool names and semantics are unchanged; only the internal implementation is in flux.

### Regenerating this doc

The tool list is extracted mechanically from the `tool!(...)` invocations in `crates/konnect-core/src/tools/*.rs`. To regenerate after adding tools, re-run the same extraction and re-verify counts against `registry.rs::ALL_TOOLSETS` — the row count in each table here must equal each toolset's `tool_count`.
