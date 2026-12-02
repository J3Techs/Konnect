# Konnect MCP API migrations

Konnect's tool schemas are public API. This file records intentional argument
removals and the supported replacement workflow.

## Unreleased: `render_board_3d` renders the board from any view, and no render is written beside the board

`get_board_2d_view` passed only `--output`, `--width` and `--height` to
`kicad-cli pcb render`, so the top view at basic quality, returned as base64,
was the only 3D picture Konnect could make. `render_board_3d` in the
`pcb_export` toolset carries the rest of what `kicad-cli pcb render` of KiCad
10.0.7 offers. Each option names its kicad-cli flag in the schema:

| Option | kicad-cli flag |
|---|---|
| `output` | `--output` (`.png`, or `.jpg`/`.jpeg` for JPEG) |
| `width_px`, `height_px` | `--width`, `--height` |
| `side` | `--side` (`top`, `bottom`, `left`, `right`, `front`, `back`) |
| `quality` | `--quality` (`basic`, `high`, `user`, `job_settings`) |
| `background` | `--background` (`default`, `transparent`, `opaque`) |
| `preset` | `--preset` |
| `use_board_stackup_colors` | `--use-board-stackup-colors` |
| `floor` | `--floor` |
| `perspective` | `--perspective` |
| `zoom` | `--zoom` |
| `pan` | `--pan 'X,Y,Z'` |
| `pivot_cm` | `--pivot 'X,Y,Z'` |
| `rotate_degrees` | `--rotate 'X,Y,Z'` |
| `light_top`, `light_bottom`, `light_side`, `light_camera` | `--light-top`, `--light-bottom`, `--light-side`, `--light-camera` (one number or `[r, g, b]`, each 0-1) |
| `light_side_elevation_degrees` | `--light-side-elevation` (whole degrees, 0-90) |
| `define_vars` | `--define-var KEY=VALUE`, once per entry |
| `variant` | `--variant`, one per call |

An option left out adds nothing to the command line, so kicad-cli's own default
applies. A value that is present and malformed is refused as
`invalid_argument` naming the field; it is never dropped.

- With `output`, the picture is rendered into a staging directory beside the
  destination and published once kicad-cli produced it, so a failed or
  timed-out render leaves a previous file in place. The reply states `output`,
  `format`, `width_px` and `height_px` as read back from the file, `bytes`,
  `elapsed_ms` and `kicad_cli_options` (the arguments between `--output <path>`
  and the board). The image is not returned unless `inline` is true.
- Without `output`, the picture is rendered in a temporary directory, returned
  as image content after the same report, and the directory is removed.
- A picture returned inline is at most 4000 px on a side, the limit
  `get_board_2d_view` has always had. One that is only written to `output` may
  be up to 8192 px. A size outside the limit is refused, not clamped.
- kicad-cli gets `timeout_seconds` (default 1800, 10 to 14400) instead of the
  ten minutes other kicad-cli calls get. A render over the limit is stopped and
  the call fails naming the limit; a kicad-cli failure comes back with what
  kicad-cli printed. While it runs the call sends `notifications/progress`
  every ten seconds to a client that sent a `progressToken`.

`get_board_2d_view` keeps its schema, its defaults (800 x 600, clamped to
100-4000) and its base64 PNG reply. It no longer writes `<board>.render.png`
beside the board for the duration of the call: the picture is rendered in a
temporary directory.

Three things kicad-cli itself does, which Konnect does not change:

- It can write a few pixels fewer than asked: 10.0.7 on Windows gave
  1176 x 784 for 1200 x 800 and 3976 x 2632 for 4000 x 2667. The reply's
  `width_px` and `height_px` are the file's; `kicad_cli_options` holds what was
  asked.
- For a board with no `<name>.kicad_prl` beside it, kicad-cli 10.0.7 creates
  one. `render_board_3d` lists it under `kicad_cli_created` when that happened.
  An existing `.kicad_prl` is left as it is.
- An unknown `preset` name renders without an error.

Every kicad-cli call is now stopped when it passes its time limit or when its
tool call ends first. Before, a kicad-cli that timed out kept running and could
write its output after the call had already failed.

## Unreleased: `open_board_editor` and `close_board_editor` open and close the PCB editor on a board

`launch_kicad_ui` starts the KiCad project manager, where the PCB editor is
opened by a click Konnect cannot make, so an agent that needed a live board
had to ask the user to open it, and one that needed the board closed for a
closed-board tool had to ask the user to close it. Two tools in the
`verification` toolset do both.

`open_board_editor { board, timeout_seconds? }`

- If a KiCad that Konnect can reach already holds the board (at any endpoint,
  see the entry below), nothing is started: `status: "already_open"`, with the
  `endpoint` that holds it.
- Otherwise the standalone PCB editor of the configured KiCad installation is
  started on the board file and the call waits (default 90 s) until an
  endpoint reports the board open: `status: "opened"`, with `endpoint`, `pid`
  and `binary`. The editor is the `pcbnew` beside the configured
  `kicad_binary` (`pcbnew.exe` on Windows; inside the macOS bundle,
  `Contents/Applications/pcbnew.app/Contents/MacOS/pcbnew`), found the way
  `run_closed_board_edit` finds it. There is no separate configuration key.
- It refuses, starting nothing, when KiCad's sibling lock
  (`~<board>.kicad_pcb.lck`) is present although no reachable KiCad holds the
  board (`kicad_lock_present`, or `kicad_lock_unreadable`): an editor Konnect
  cannot reach owns the board, or one crashed. It also refuses while a KiCad
  answers without settling whether it holds the board
  (`board_state_unknown`).
- An editor that is started but does not answer in time is reported as
  `editor_not_addressable` with its `pid`; a second call waits for that same
  process instead of starting another.

`close_board_editor { board, save? = true, timeout_seconds? }`

- Only an editor this server process started is closed: by
  `open_board_editor`, or by `run_closed_board_edit` when it reopened the
  board. For any other editor, and for a lock with no reachable editor behind
  it, the call refuses with `editor_not_started_by_konnect` and the user has
  to close it. A user's own KiCad is never closed.
- With `save` (default) the board is saved through IPC first; a refused save
  leaves the editor open (`save_failed`). The editor is then sent the request
  its close button sends, and the call waits (default 30 s) until the process
  has exited and KiCad has removed its lock: `status: "closed"`.
- Nothing is forced. A process is never signalled or killed and a lock is
  never deleted, because an editor ended that way leaves its lock and possibly
  unsaved work behind. An editor that stays open, for example behind the
  unsaved-changes prompt when `save` is false, is `editor_not_closed`.
- The close request is addressed to the one editor this server started: a
  window id on Windows and Linux, the process id on macOS (an Apple event sent
  with `Application(<pid>).quit()`). Another PCB editor the user has open,
  also a second standalone one from the same application, is not touched.
- After `closed`, `closed_board_tools_ready` is true and closed-board tools
  accept the board in the same server session. The record that this server
  saw the board live is cleared only here: after this server's own editor was
  seen to exit, with the lock gone and no reachable KiCad holding the board.
  Every other outcome leaves that record, and the `unsafe_file_fallback`
  refusals it causes, as they were.
- If nothing holds the board and no lock is present, the result is
  `status: "not_open"` and nothing is done.

Both results carry `status`, `message`, `board`, `endpoint`, `pid`, `binary`,
`started_by_konnect`, `next_action` and `elapsed_ms`; `open_board_editor` adds
`launched`, `close_board_editor` adds `saved` and `closed_board_tools_ready`.
A refusal is `isError` with `error.kind: "plan_blocked"`, the tool as
`operation` and the status as the one reason: `board_state_unknown`,
`kicad_lock_present`, `kicad_lock_unreadable`, `launch_failed`,
`editor_exited`, `editor_not_addressable`, `editor_not_started_by_konnect`,
`save_failed`, `close_request_failed`, `editor_not_closed`.

The window handling is `run_closed_board_edit`'s: tested on Windows there;
the Linux (`wmctrl`, X11 or XWayland) and macOS (`osascript` quit of the
standalone `pcbnew` application) paths are implemented and untested. The two
new tools have not been run against KiCad on any platform; their decisions
are covered by tests that script the editor. On Windows a PCB editor started
while another KiCad process owns the IPC address is not reachable (see the
entry below), so `open_board_editor` reports `editor_not_addressable` there.

`launch_kicad_ui`'s description now says that it starts the project manager
and names `open_board_editor`; its behaviour is unchanged.

## Unreleased: a board open in a second KiCad process is reached, and `open_project` lists every endpoint

KiCad's API server listens on `<temp dir>/kicad/api.sock`. A KiCad process
that finds that file already there listens on `api-<pid>.sock` beside it
instead: a second project manager, a standalone PCB editor started beside the
project manager, and, because KiCad can leave `api.sock` behind when it exits,
every KiCad started after such an exit. Konnect dialled the one address it was
configured with (or found at startup). A board open in any other KiCad process
was reported as not open, live-only tools refused it, and the hybrid tools
fell through to the saved file, where only KiCad's sibling lock stood between
the edit and that editor's next save.

A board-targeted call now asks every KiCad endpoint in the configured
endpoint's directory (`api.sock` and each `api-<pid>.sock`) and runs against
the one whose open documents include the requested board. The live-board
observation that guards later file fallbacks is recorded the same way,
whichever endpoint held the board, so a board held by any reachable KiCad
counts as live and never as closed.

- Looking for endpoints reads the socket directory and never connects, and
  lists only sockets this user owns. A socket file with no listener behind it
  fails its NNG dial at once and is passed over without an error.
- When no endpoint holds the board, the caller acts on the answer that permits
  least: an endpoint that did not settle the question (busy, timed out)
  outranks one that listed other boards, which outranks one with no PCB
  editor, which outranks one that was never reached. The lock check on every
  file fallback is unchanged.
- The configured endpoint, and the endpoint that last held the board, are
  given the usual 30 s to list their documents; any further endpoint is given
  5 s, so a KiCad that is not answering delays a call by that much at most.
- With one endpoint nothing changes: it is asked once, as before, and its
  answer is the one acted on.
- Only an address in KiCad's own naming has siblings: `ipc://…/api.sock` or
  `ipc://…/api-<pid>.sock` (or the same as a bare path). A TCP address or a
  socket path of your own choosing is used alone, as before.
- Linux and macOS only. On Windows the endpoint is a named pipe, and KiCad
  decides between the two names by looking for `api.sock` as a file, which a
  pipe is not; a second KiCad process there gets no endpoint of its own, and
  the sibling lock remains the only evidence of it.

`open_project` asks every endpoint and adds two fields. `endpoints` lists the
configured endpoint and each further one that answered, with `ipc_address`,
`configured`, `ipc_available`, `ipc_failure` (the configured endpoint's Ping
only), `open_boards` and `open_boards_error`. `requested_endpoint` is the
address of the endpoint holding the board asked about, or null.
`ipc_available`, `kicad_ui_running`, `open_boards` and `open_board_count` now
speak for all endpoints together, so `ipc_available` is true and `ipc_failure`
null when a further endpoint answered although the configured one did not;
the configured endpoint's own failure is under `endpoints[0].ipc_failure`.
`ipc_address` and `open_boards_error` still describe the configured endpoint.

`export_specctra_dsn` dials the endpoint holding its board. Tools that are not
about one board (`save_project`, `check_kicad_ui`, `launch_kicad_ui`, the
editor state, selection and cross-probe tools) still use the configured
endpoint. `run_closed_board_edit` still refuses a PCB editor that is a window
of the project manager; on Linux and macOS the editor it reopens beside
another KiCad process is now found at its own endpoint.

## Unreleased: `create_footprint` writes Reference and Value properties, and `closed_initial` imports exactly one of each

`create_footprint` wrote a footprint's Reference and Value as
`(fp_text reference …)` and `(fp_text value …)`, the spelling KiCad stopped
writing with version 8, after the pads and graphics. The file therefore held
no `(property "Reference" …)` or `(property "Value" …)`, and a footprint with
no pads held neither field in any spelling.

KiCad assigns a footprint's one Reference from every clause that states it,
`(property "Reference" …)` and `(fp_text reference …)` alike, in file order,
so the last one is what it keeps. A library file with the properties added by
hand above the `fp_text` clauses therefore reads in KiCad with the `fp_text`
text. `update_pcb_from_schematic` with `backend: "closed_initial"` set the
instance's reference and value in the first clause only: the board it wrote
read back correctly from the file, and the first time KiCad loaded and saved
it the part was `REF**` with the library's value, its pads still on their
nets.

- `create_footprint` now writes `(property "Reference" "REF**" …)` on F.SilkS
  one millimetre above the courtyard and fab outline, and
  `(property "Value" "<name>" …)` on F.Fab one millimetre below, after the
  description, in the layout of KiCad's own libraries. It writes them for a
  footprint without pads too, around the origin. The name is escaped as a
  string. `set_footprint_metadata`, `set_footprint_graphics`,
  `edit_footprint_pad` and `set_footprint_models` leave them as they are.
- `closed_initial` gives every imported footprint exactly one Reference and
  one Value. Of several library clauses for one field it carries the last,
  the one KiCad reads from the library, with the instance's text, and removes
  the earlier ones. On a board of format 20230620 or later (KiCad 8) an
  `fp_text` field is written as a property, keeping its position, layer and
  effects, and a field the library lacks is written new, visible, above
  (Reference, F.SilkS) or below (Value, F.Fab) the pads. On an older board,
  which reads a footprint `(property …)` as a plain key and value, an
  `fp_text` field keeps its spelling and a footprint with neither spelling is
  refused, as before.
- The import's readback refuses a footprint that states its Reference or
  Value more than once.

Arguments and results are unchanged. A footprint file written by an earlier
`create_footprint` keeps working: it imports with its `fp_text` fields turned
into properties. Regenerate it, or delete its two `fp_text` clauses after
adding properties by hand, if the file itself should carry properties; KiCad's
footprint editor also rewrites it that way on save.

## Unreleased: `initialize` always carries drawing instructions, and `batch_connect_to_net` reports label-only parts

A sheet built as parts with a net label on every pin and no wires between
them nets up and passes ERC, but a reader has to match names to learn what
each part connects to. The rule against it lived only in the bundled
`kicad-schematic` skill, which a client reads only if `konnect init` wrote it
where that client looks: a client with another configuration directory, or one
that reaches the HTTP server directly, never saw it.

- The `initialize` result's `instructions` is now always present. It holds the
  standing drawing instructions (wires inside a functional block, labels at
  its boundary, power symbols for rails, inspect the render). The one-line
  guidance notice, when there is one, follows after a blank line. A client
  that treated the field's presence as "guidance is out of sync" must look for
  the notice text instead; `get_installation_info` remains the structured
  source.
- `batch_connect_to_net` adds `drawing_style` to its result when the call puts
  a label on both pins of a two-pin part: `label_only_parts` lists the
  references in call order, and `advice` says what to do instead. The field is
  absent otherwise. Nothing is refused and the edit is unchanged.
- The descriptions of `connect_to_net` and `batch_connect_to_net` say what the
  tools are for and that neighbouring parts are joined with wires.

## Unreleased: live placement creates a footprint's rule areas, or refuses

A library footprint can own zones: the keepout under a Tag-Connect header, the
antenna clearance of an RF module (229 of the footprints KiCad 10.0.7 ships
carry 475 of them, all rule areas). With the board open in KiCad, Konnect
built the footprint from its pads, drawings, fields and library data and sent
that, so the footprint reached the board without its keepouts and the result
said nothing. The closed-board placement already kept them.

KiCad 10's API does take a footprint's zone, as one more item of the
footprint, so the live paths now send it, in board coordinates and on the
layers of the library zone that the board has enabled (as KiCad's own
placement does for `*.Cu` or inner layers):

- `place_component` and `add_mounting_hole` (live path),
- `place_component_array` and `duplicate_component`,
- the footprints `update_pcb_from_schematic` adds.

Arguments and successful results are unchanged. What is new is a refusal. A
rule area's typed message has no field for a zone's copper-pour settings
(`connect_pads`, `min_thickness`, `fill`), so a zone created through the API
is saved with KiCad's own values for them (`clearance 0`, `0.25`,
`thermal_gap 0.5`, `thermal_bridge_width 0.5`). They do nothing on a rule
area, but KiCad's library check compares them, and a footprint whose library
zone says anything else (`0.254` and `0.508` in 103 of the 229 stock
footprints, the Tag-Connect ones among them) would be reported as
`lib_footprint_mismatch`. Such a footprint is refused before anything is sent,
as is one with a zone the message cannot describe at all (a copper zone, a
placement rule area, more than one outline):

- `place_component`, `add_mounting_hole`, `place_component_array` and
  `duplicate_component` return `plan_blocked`, naming the footprint, each zone
  and why. Place the footprint with the board saved and closed, where
  `place_component` copies the library footprint whole;
  `run_closed_board_edit` does the save, close, placement and reopen on an
  open board.
- `update_pcb_from_schematic` reports the footprint as
  `unsupported_library_footprint` in the dry run, as it does for any footprint
  it cannot place. Place it as above and plan again.

`update_footprints_from_library` already refused a library footprint with a
zone. It now also refuses (`footprint_update_conflict`) a placed footprint
that holds a zone its library does not, which the rebuilt definition would
have deleted. Live moves, rotations and flips were never affected: they send
back the footprint KiCad holds, zones included.

## Unreleased: a server started before KiCad reaches it without a restart

The KiCad IPC address was resolved once, at startup: `ipc_address`, then
`KICAD_API_SOCKET`, then KiCad's default endpoint if something was listening
there. A server started with no KiCad running found nothing and kept a blank
address for its whole life. An editor opened afterwards was never reached:
live-only tools kept failing as unconfigured, and the hybrid tools kept
editing the saved file of a board that editor now held, where only KiCad's
sibling lock stood between the edit and the editor's next save. The remedy was
to restart the server.

A server whose startup resolution found nothing now looks at KiCad's default
endpoint again when a tool call needs KiCad. Looking reads the pipe namespace
(Windows) or the socket's metadata (Linux, macOS) and never connects; a look
that finds nothing is not repeated for one second, so calls made with no KiCad
running cost about a millisecond once a second; an address, once found, is
kept, and the server log records it. Nothing changes for a server that had an
address at startup, whatever its source: it is used as it is and nothing is
looked for. Only the default path is looked at, so a KiCad listening elsewhere
still needs `ipc_address` or `KICAD_API_SOCKET`.

No tool's arguments or results change shape. What changes is which path a
call takes after KiCad starts: the tools that prefer a live editor use it,
`check_kicad_ui` and `open_project` report the editor and the address found,
and `run_closed_board_edit` can find the editor it reopened. In
`get_installation_info`, `ipc` still describes the startup resolution.

## Unreleased: a board KiCad reports as not open is not edited beside its lock

When a reachable KiCad answered that the requested board is not among its open
documents, the mutating board tools edited the saved file on that answer
alone. The answer speaks only for the process that gave it. A second KiCad
process can hold the board without being the one that answered: two
standalone PCB editors, or an editor started beside one that already owns the
IPC address, share one address and the first keeps it, so the second holds its
board unreachably. KiCad's sibling lock (`~<board>.kicad_pcb.lck`) is the only
evidence of that editor, and the file was edited beside it; the editor's next
save then discarded the edit.

The unreachable-KiCad and project-manager-only answers already required that
lock to be absent. "Not open" now follows the same rule in both write gates: a
lock present or uninspectable refuses with `unsafe_file_fallback`
(`kicad_lock_present` / `kicad_lock_unreadable`) and the file is not touched.
Without a lock the edit proceeds as before, and `fallback_reason` stays
`board_not_open`; its message and the warning now say that no lock was
present. No argument changes.

Tools that newly refuse in that state, where they used to edit the file:

- the hybrid tools with a saved-file path: `place_component`,
  `move_component`, `rotate_component`, `flip_component`,
  `set_component_placements`, `add_mounting_hole`, `add_board_outline`,
  `set_board_size`, `add_board_text`, `add_board_graphics`,
  `delete_graphics`, `import_svg_logo`, `add_zone`, `add_copper_pour`,
  `add_zones` and `delete_zones`;
- the file-only tools behind the open-board guard: `create_netclass`,
  `assign_net_to_class`, `remove_netclass_patterns`, `set_design_rules`,
  `set_predefined_sizes`, `place_decoupling_caps` and
  `refine_placement_force_directed`.

The live-only tools that go through the same gate (`edit_footprint_fields`,
`update_footprints_from_library`, `update_pcb_from_schematic`,
`repair_corrupted_footprints`, the footprint graphic tools) never edited the
file; beside a lock they now answer with this refusal instead of their "board
is not open" one. Tools behind the closed-board proof (`set_closed_board_stackup`,
`set_pad_fabrication_properties`, `set_footprint_field_values` and the other
closed-board editors) already checked the lock themselves and are unchanged,
as are reads: a board reported not open is still read from the saved file.

If the lock is a leftover from a KiCad that crashed, open the board in KiCad
and close it again, or delete the lock yourself once you know no editor holds
the board.

## Unreleased: the rip-up stage spends no try behind a zone fill, reports its progress and can be stopped

No argument changes. What changes is how long the native router's rip-up
and retry stage (`rip_up`, default `own`) takes on a board whose pours are
filled around its tracks, what it reports there, and what a caller sees
while it runs.

On such a board the saved fill is a wall to every other net, and each
negotiation over it is slow: the router paints every fill polygon into its
search rasters, node by node. The stage ran several of them (a probe, up to
five tries a round, two more probes to name blockers) for connections whose
only way was across the fill, which no rip-up moves. Measured on a 44 x 30 mm
four-layer board with both outer pours filled, four threads:

| Run | Stage before (whole job) | Stage after (whole job) |
| --- | --- | --- |
| First job, `rip_up: own` | 2076 s (2890 s) | 14 s (910 s) |
| Second job on the routed board, `rip_up: unlocked` | 1534 s (2010 s) | 7 s (655 s) |
| One net (`nets`), `rip_up: own` | 108 s (227 s) | 2 s (134 s) |

The first job takes 812 s with `rip_up: none`, the second 504 s: the stage
now adds seconds to a job, not minutes. No run ends with more open
connections than before: each whole-board run joins one more (a path the
probe found that nothing blocks, see below; KiCad's DRC counts one
unconnected item fewer and no new violation with the plan applied), the
one-net run the same. With the pours unfilled the same jobs take a few
seconds either way, and their plans are byte for byte what they were.

What is different:

- **A connection behind a fill gets no try.** The stage's probe now reads
  another net's saved fill as crossable, like a zone named in `carve_zones`,
  and checks its paths against the real fill afterwards. A connection whose
  probe path crosses a fill is reported in `rip_up.still_open` (and in
  `unrouted`) with `blocked_by` naming the fill's net as `zone_fill`, and
  nothing is ripped or routed for it. Before, such a connection was tried
  when a way around the fill existed that crossed only copper the stage may
  rip; that way is no longer looked for. Declare the zone crossable
  (`carve_zones`, `carve_zone_nets`) when it will be refilled, and the stage
  works across it as on any other board. A fill that is no wall to the
  router (on a layer it does not route on, or declared crossable) is never
  named a blocker; before, the widest probe could name a plane a via passes
  through.
- **A new reason, `not_tried`.** In `blocked_by`, copper the stage may rip
  read `ripping_did_not_help` even when no try had ripped it for that
  connection (another of its blockers was locked, a fill, or out of scope).
  It now reads `not_tried` then, and `ripping_did_not_help` only for a net
  a try really ripped for that connection.
- **A path nothing blocks is kept, not searched for again.** When the probe
  finds a path for an open connection that collides with nothing, the stage
  keeps that path if it passes the exact check and the board then has fewer
  open connections. It is listed in `rip_up.attempts` with `order`
  `probe_path` and no `ripped_nets`. Before, the connection was routed again
  from scratch (`order` `stuck_first` with no `ripped_nets`).
- **Progress.** While the stage runs, the job's `stage` reads `rip_up`
  instead of `route`, and `progress.jsonl` gets events of stage `rip_up`:
  `start` (`mode`, `open`, `stuck`), `probe` per round (`round`, `stuck`,
  `rippable`, `unblocked`, `behind_zone_fill`, `no_path`), `attempt`
  (`round`, `order`, `stuck_nets`, `ripped_nets`, `open_before`) and
  `attempt_done` (`round`, `order`, `open_after`, `accepted`) per try, and
  `stopped` (`rounds`, `open_before`, `open_after`, `stopped`) when it ends.
  The `rip_up` event `done` or `restored` after the clear stage is as
  before.
- **Stopping.** `stop_native_route_job` and `time_limit_seconds` still stop
  a job at its next stage boundary, and the route stage as a whole is not
  interrupted. Its rip-up stage now ends at its next probe or try once a
  stop is asked for or the limit has passed: what it has kept so far stays,
  `rip_up.stopped` reads `stop_requested`, and the job then stops after the
  route stage as before. `route_native_region` runs in the calling process
  and is not stoppable.

For code that links the router: `pipeline::route_board_hooked` takes a
`RunHooks` (`rip_up`: told each `RipUpEvent`; `stop`: asked before each
probe and try); `route_board` and `route_board_with` are unchanged. The
telemetry counter `pipeline_rip_up_routes` counts the negotiations the
stage ran, probes included.

The slow negotiation itself is not changed here: a job on a board with
filled outer pours still takes minutes in the stages before this one.

## Unreleased: the native router and `apply_route_plan` judge a plan by one strict lint, on the board

`apply_route_plan` under `geometry_check: strict` and the native router did
not judge copper the same way, so a route job could write a plan its own apply
refused. Three differences are closed.

**One bend limit.** The optimizer accepted an edit that left a bend of 89
degrees or more; the apply refused anything under 90. The strict limits (bends
of 90 degrees or more, 0.25 mm jogs) now have one definition that both read,
so the optimizer takes no edit the apply refuses. 90 is what every other
geometry lint defaults to (`add_routing`, `lint_board_geometry`,
`build_route`) and what the router's search already kept to on a board with no
`track_angle` rule. A plan with a bend between 89 and 90 degrees was refused
before and still is; what changes is that the router no longer draws one.

**The plan's joints are read on the board.** The apply linted the routing
file alone, while the optimizer accepted its edits with the board's tracks of
the same net in view. Where a board track ends on a plan bend the two read the
copper differently: the optimizer saw a three-way junction, the apply a bend,
and a short plan track beside it was refused as a `short_jog` or `hairpin`
that is not one on the board. The lint now takes the board's straight tracks
of the plan's nets and layers into account when it forms the joints (without
those `replaces_file` names, and without tracks the plan repeats exactly), so
such a plan is accepted.

What counts against a plan is unchanged in kind: shapes made of the plan's own
tracks. A defect that needs a board track to exist (a plan track meeting a
board track at a sharp angle, a track of one ending on the middle of a track
of the other) is not a strict-lint defect, as it was not before: no edit of
the routing file mends the board's track, and the router does not shape its
copper against same-net board tracks. `lint_board_geometry` reports those on
the board. The shape of `geometry` and of each defect is unchanged.

The open board is what the plan is judged among, so the strict refusal is now
made after KiCad has been asked for the board's tracks (and still before
anything is deleted or created). A plan that will be refused is still refused
with no open board: when none is reached, the same lint runs among the tracks
of the saved board file and the message says the verdict is the saved file's.
A plan that passes there gets the usual error for the missing board. The
refusal message now says "Nothing was deleted or created" when `replaces_file`
was given, and "Nothing was created" otherwise; both were always true.

`plan_lint` and `fanout_plan_lint` of `route_native_region` and of a finished
`start_native_route_job` are that same lint, at the same limits, among the
saved board's tracks (the board without the copper a `rip_up: unlocked` run
replaces). With the board saved and unchanged between the run and the apply,
`passes_strict` and the apply's verdict are the same function on the same
input.

**Copper no optimizer pass judged.** With `optimize: false`, and for a net
the optimizer's guard put back as routed, copper reached the plan without any
lint. It is still written: nothing in the router redraws it safely. When the
guard puts nets back and the strict lint finds a defect in one, the
optimizer's repair passes (junction splitting, stub pruning, junction
squaring, pad-entry trimming, jog smoothing; no pull-tight, corner cuts or via
removal) now run on those nets alone, behind the same gates and guard, and
are kept only when the plan then has fewer defects. The report says what that
did in the new `lint_repair` (`nets`, `defects_before`, `defects_after`,
`kept`; `null` when it did not run) and a `lint_repair` stage record. Whenever
the written plan does not pass, `warnings` now carries a line saying that the
apply will refuse it, how many defects of which kinds, and why they are there;
`plan_lint` lists them as before. `optimize: false` is honoured: such a plan
is reported, not repaired.

Callers that passed plans with bends between 89 and 90 degrees see no change
(they were refused). No plan that was accepted is now refused; a plan applied
onto a board that already holds tracks of the same nets may be accepted where
it was refused as a jog or hairpin.

## Unreleased: `edit_component` moves a misplaced footprint zone back with `library_zones`

`edit_component` gains a fourth closed-board aspect, `library_zones`, beside
`attributes` and `reference_field`; give only one aspect per call. It is the
repair for an `audit_manufacturing` finding of kind `misplaced_footprint_zone`
whose `test` is `library_outline`, and that finding's `recommendation` now
names it. No existing argument or result changes.

- `library_zones: {}` is a dry run. It resolves the footprint's library and
  reports each of the footprint's own zones with a `state`: `in_place`,
  `misplaced` (the library's zone, vertex for vertex, somewhere else) or
  `not_in_library` (not the library's shape: reshaped on the board, or the
  library changed since). For a misplaced zone it gives `before` and `after`
  (centre, bounding box, and the points when there are at most 32). `status`
  is `ready` or `noop`, and `revision` covers the saved board and the library
  footprint.
- `library_zones: {"restore": true}` writes, optionally bound to a dry run
  with `expected_revision`. Each misplaced zone's outline becomes the library
  outline at the footprint's position, rotation and side, which is where KiCad
  saves it for an instance placed there. Its `(filled_polygon …)` blocks are
  removed and its `(fill yes …)` loses the `yes`, since a fill computed where
  the zone was is stale; refill zones in KiCad afterwards. Zones that are
  `in_place` or `not_in_library` are never touched, and every byte outside the
  rewritten clauses is kept, which the write checks on readback.

It needs the exact board closed in KiCad (`run_closed_board_edit` runs it on a
board KiCad has open) and the footprint's library resolvable; otherwise it
returns `plan_blocked` and writes nothing. A zone reported by the
`footprint_extent` test has no library outline to go back to and is not
repaired here: update the footprint from its library in KiCad.

## Unreleased: `audit_manufacturing` reports a footprint zone left away from its footprint

No argument changes. `audit_manufacturing`, and through it
`run_design_review` with a `board`, gains one finding and one result field.

KiCad saves a placed footprint's own zones (the keepout under a Tag-Connect
header or an antenna, the copper of a net tie) in board coordinates. Konnect's
saved-file placement, move, rotate, flip and closed-board import used to treat
them as relative to the footprint, so a board they wrote can hold a footprint
at one place and its keepout at another, often off the board. Those tools now
carry the zone, but a board written before keeps the damage, and neither
KiCad's DRC nor any Konnect tool reported it.

Each such zone is now a finding with `category: "dfm"` and
`kind: "misplaced_footprint_zone"`. Beside the usual `severity`, `component`,
`issue` and `recommendation` it carries `footprint` (reference, library id,
UUID, position, rotation, side), `zone` (UUID, `kind` `rule_area` or `copper`,
layers, centre and bounding box as saved), `expected`, `distance_mm` and
`test`, which names the test that produced it:

- `library_outline`: the library footprint resolved and holds a zone of this
  shape, and the saved zone is not where that outline lands at the footprint's
  position, rotation and side. `expected` is that outline's centre and
  bounding box, with its points when there are at most 32. A zone the library
  does not describe (reshaped on the board, or a library changed since) is not
  judged by this test.
- `footprint_extent`: the library could not be read, or holds no zone of this
  shape. The zone is reported only when it lies further from the footprint's
  position than everything else the footprint holds, by a margin of at least
  10 mm. `expected` is the footprint's position and that distance.

`severity` is `error` when the zone is clear of the footprint altogether
(always so for `footprint_extent`), and `warning` when it is at the footprint
but not where the library puts it. An `error` makes `run_design_review` answer
NOT READY. Every footprint of KiCad's stock library that has a zone, placed by
KiCad 10.0.7 at several rotations and on both sides, passes both tests.

The result's new `footprint_zones` object counts the footprint zones checked,
how many by each test, how many could not be read, and how many are misplaced.
Other findings and fields are unchanged; findings that are not of this kind
still have no `kind`.

## Unreleased: the HTTP server stops in order, and a stopped server takes its tool calls' child processes with it

No tool's arguments or results change. What changes is what a client of an
HTTP server (`transport = "http"` or `"both"`) sees when that server is
stopped, and what is left running afterwards.

A standalone server now handles the stop signals: SIGINT and SIGTERM on Linux
and macOS; Ctrl+C, Ctrl+Break, console close, logoff and system shutdown on
Windows. Before, the signal ended the process on the spot: every call in
flight lost its connection, and the exit status was the signal's (on Windows
`0xC000013A`). Now the server stops accepting connections, answers the
requests it is already handling for up to `http_shutdown_grace_seconds`
(new startup setting, default 10), and exits with status 0. A request sent
after the signal is refused or gets no answer; a call still running when the
grace period ends, or when a second signal arrives, loses its connection as
before. An open SSE stream on `GET /mcp` is ended by the server when it starts
to stop. The stdio transport and a server embedded in KiCad are unchanged.

`kicad-cli` and the `java` of `route_specctra_dsn` and `check_freerouting` are
started differently on Windows, under every transport:

- They are held in a job object that the system closes when the server
  process ends, so a server that is killed outright no longer leaves them
  running. Before, a killed server left the `java` of a `route_specctra_dsn`
  call routing on its own, and while such a child lived the client's
  connection stayed open with no answer coming.
- They get a hidden console of their own instead of sharing the server's.
  A Ctrl+C or Ctrl+Break typed at the server used to reach them directly and
  end them, so the call the server was waiting for failed with
  `kicad-cli exited with -1073741510`; it now finishes.

Route job runners (`start_native_route_job`, `start_specctra_route_job`) are
not part of this: they survive a stop or a kill of the server as before.
On Linux and macOS only the signal handling is new; a server killed with
SIGKILL still leaves such a child running. See
[Stopping the HTTP server](TROUBLESHOOTING.md#stopping-the-http-server).

## Unreleased: live footprint field edits and legacy repairs refuse footprints with pad fabrication properties

KiCad 10's `Pad` protobuf has no fabrication-property field and
`FOOTPRINT::Deserialize` re-creates a footprint's pads from it, so a live
whole-footprint update drops `pad_prop_heatsink`, `pad_prop_bga` and the rest
without any readback being able to show it. The guard that already covers the
placement, value, graphic, model, library-refresh and schematic-sync tools was
missing from three tools that send a whole footprint back through
`UpdateItems`. They now run it before anything is sent, on the dry run as well
as the apply, and refuse any footprint whose saved-board copy or library
footprint carries a pad fabrication property, or for which neither can be read
(a board never saved, with an unresolvable library):

- `edit_footprint_fields` returns `plan_blocked`. The tool is live only, so
  there is no closed-board path of its own. With the board saved and closed,
  `set_footprint_field_values` sets, creates or removes field values and
  `edit_component` with `reference_field` (or `set_reference_field_presentations`)
  changes the Reference field's presentation, both in the saved file with every
  pad clause kept. Other field presentation changes on such a footprint have to
  be made in KiCad itself.
- `set_footprint_field_values`, on a board KiCad holds open, returns
  `plan_blocked` for the whole batch when any footprint it would change is such
  a footprint. Save the board, close it in KiCad and repeat the request, or
  nest the request in `run_closed_board_edit`, which saves, closes and reopens
  the editor around it: the closed-board path changes only the named values. A
  footprint the request names but would not change is not sent and does not
  block the batch.
- `repair_corrupted_footprints` reports each such footprint as a
  `fabrication_property_rebuild_refused` diagnostic with status `conflict` and
  `applied: false`, and repairs nothing, as for its other diagnostics. This is
  new for a property the saved board carries and the library footprint does
  not, and for a footprint neither source can speak for; a property in the
  library footprint itself already stopped the repair as
  `library_pad_parse_failed`, and still does.

A request these tools used to accept can therefore now be refused; nothing
else about their arguments or results changes. A footprint whose pads carry no
fabrication property is edited as before, provided the board has been saved at
least once or its footprint library resolves.

## Unreleased: the native router rips up and retries copper that fences a connection in

A native route job never moved copper once negotiation and its rescue rounds
were over, and never moved copper the board already held, locked or not. A
track along a pin row that sealed the next pin in left that pin's connection
`unreachable`, and a second job on the board with the first plan applied
found the same wall and routed nothing.

`start_native_route_job` and `route_native_region` now end native routing
with a rip-up and retry stage, set by the new `rip_up` argument:

- `own` (the default): copper this run routed may be ripped. Copper the
  saved board holds is left alone, as before.
- `unlocked`: the saved board's unlocked tracks, arcs and vias may be ripped
  too. Locked copper, pads, zones, nets that have a zone, excluded classes
  and nets outside `nets` or `region` never are.
- `none`: the stage is skipped (the earlier behaviour).

For each connection still open the stage finds the nets whose copper its
path would have to cross, rips those nets whole, routes the stuck connection
first and then the ripped nets (and, when that does not pay, once more with
all of them negotiated as one batch). A try is kept only when the whole
board has fewer open connections after it; otherwise nothing of it stays. A rip set
already tried for the same connections is not tried again, and the stage
runs at most four rounds. Should the optimizer and the clear stage then leave
more connections open than the stage started with, the job is done again
without it, so asking for rip-up never ends with more open connections.

The job report (`get_native_route_job`'s `report.rip_up`, and
`route_native_region`'s `rip_up`) gives `rounds`, `open_before`,
`open_after`, `attempts` (the nets ripped, for which stuck nets, in which
`order`, the nets left open and whether the try was kept), `rerouted_nets`, `ripped` and `still_open`: each
connection left open with the nets blocking it and why they were not ripped
(`locked`, `board_copper_not_requested`, `plane_net`, `out_of_scope`,
`excluded_class`, `zone_fill`, or `ripping_did_not_help`). `zone_fill` names
another net's filled zone: a pour refilled around the tracks already on the
board walls in whatever was not routed before the refill, and no rip-up
moves it. Route such a board with the pour unfilled, or the zone carved.

The stage works with the run's other options. A connection of a plane net
left to its plane is not a stuck connection: it is never routed or ripped
for, and `open_before`, `open_after` and each attempt's counts leave such
connections out, so they are lower than `unrouted.total` by the connections
listed there as `left_to_plane`. A net with a zone is never ripped,
`plane_nets_as_tracks` or not. A net routed again keeps its `track_widths`
width, by net or by connection. After a try that ripped board copper,
`unrouted` and the route stage's `failed` counts describe the board without
that copper. In `unrouted`, a connection the stage left open carries the
stage's `blocked_by` for exactly that pad pair beside its `reason`
(`rip_up.still_open` lists them all), and the plan is linted
(`plan_lint`) like any other.

A plan cannot hold deletions (`add_routing` reads only `tracks` and `vias`),
so an `unlocked` run that ripped board copper writes
`<output_plan stem>.replaces.json` beside the plan, the file `build_route`
already writes: `delete_uuids`, plus `ripped` with each item's UUID, kind,
net, layer and reason. The report names it as `replaces_file`; a job is
refused when that file already exists. `apply_route_plan` takes it as the
new `replaces_file` argument: after the plan's own checks it deletes exactly
those items and then creates the plan, and its result lists them in
`replaced`. It refuses, with nothing deleted or created, when one of them is
no longer a track, arc or via of the open board or is locked there.
`check_route_rules` and `delete_routing` read the same file as before.

Callers that depend on a job's plan never touching earlier copper need no
change: the default rips only what the same run drew. A native run that
leaves connections open takes longer than before, because the stage probes
them; pass `rip_up: "none"` to skip it.

## Unreleased: the native router takes a track width per net or per connection

The native router drew every track of a net at its net class width (or a
custom rule's `opt`). A power net whose current is carried by its pours had
its small feeds (a feedback divider tap, a pull-up, an LED) routed at the
power width too, where they blocked pins; `neck_down` only narrows the stub
out of a pad.

`start_native_route_job` and `route_native_region` take a new optional
`track_widths` array (native routing only):

```json
"track_widths": [
  { "net": "+5V", "width_mm": 0.3 },
  { "net": "+5V", "from": "U2.3", "to": "R12.1", "width_mm": 0.2 }
]
```

- `{ net, width_mm }` sets the width of every track the run draws for the net,
  its plane fanout stubs included.
- `{ net, from, to, width_mm }` (two pads of the net, `REF.PAD`) sets the width
  of the open connection that joins those two pads' copper, and wins over the
  net's entry. The router joins islands of copper, so a pad already joined to a
  pour stands for the whole pour. An entry whose pads no open connection joins
  directly routes nothing at its width and reports `connections: 0`. Plane
  fanout stubs are not connections: they take the net's entry.
- A width may be narrower or wider than the class width: the class width is
  the default KiCad draws with, not a rule KiCad or Konnect checks. It may not
  be below the net's minimum track width (the board minimum or a custom
  `track_width` rule's `min`) on any routable layer, nor above such a rule's
  `max`. Clearances are not changed and are checked exactly as before.
- Refused before anything is routed or a job starts, as `invalid_argument` with
  field `track_widths[<index>]`: an unknown net or pad, a pad of another net,
  one pad without the other, a width outside the limits above, a second entry
  for the same net or pad pair, and a net whose class the run leaves unrouted
  (by default every class at least 0.5 mm wide: pass `exclude_classes` without
  that class, and `nets` to keep the run to the nets you mean).

The report's `allowances.track_widths` lists every entry with `width_nm`, the
class it overrides (`overrides_class`, `class_width_nm`), `connections`, the
open connections routed under it, and for a net entry `fanout_stubs`, the plane
fanout stubs drawn at its width, so a reviewer of the plan sees that a net was
routed off its class width on purpose. The exact check, `check_route_rules`,
`apply_route_plan` and KiCad's DRC hold a track only to the minimum width, so
such a plan passes them as any other.

Without `track_widths` nothing changes: the same plan, the same report keys
and the same job spec (a job started before this change still resumes).

## Unreleased: the native router leaves plane nets to their planes and can cross zones a refill will carve

`route_native_region` and `start_native_route_job` treated a net as a plane net
only when its zone had a fill in the saved file. With the fills missing, the
only sign was `unfilled_zones_skipped` in the connectivity stage, and every
connection of GND and the power nets was then routed as ordinary tracks. With
the fills present, each pour on a routing layer was an obstacle to every other
net, and `zones_are_obstacles: false` did not change that: it reached the
optimizer's checker and never the search, so the connections under an
outer-layer pour failed as `unreachable` or `no_pin` either way.

A net that owns a copper zone, filled or not, is now left to its plane. It
gets the plane fanout's vias and no tracks; the connections that remain are
counted as `left_to_planes` in the route stage, not as failures. New
`plane_nets_as_tracks` (net names or `*` `?` patterns) routes the named plane
nets as tracks like any other net, which is what every plane net got before.
Results and job reports add `plane_nets`: per net its `fill` (`filled`,
`partly_filled`, `unfilled`), its `handling` (`left_to_plane`,
`routed_as_tracks`, `class_excluded`), `connected_by_plane` and
`connected_by_fanout` (pad labels, at most 200 listed beside the full count),
`needs_via_or_track` (every pad the plane does not join, with its layers and
the reason, never truncated), `connections_left_unrouted` and
`unrouted_connections` (those connections by their two ends, at most 200
listed). `warnings` says so for every plane net with a pad its plane does not
join, and for a plane whose pads are all joined to pieces that are not joined
to each other. In `unrouted`, which lists every connection still open with the
plan applied, such a connection carries the reason `left_to_plane` and is
listed after the run's own failures: it is never `unexplained` or
`net_not_joined`.

A plane net whose zones have no fill in the saved file is not refused: the run
still routes the other nets, leaves that net unrouted, plans no fanout for it
and says so first in the new `warnings` array, with the zones and the two ways
on (refill and save, or `plane_nets_as_tracks`). A refusal would stop a run
whose output is correct as far as it goes; routing the net as tracks would not
be.

New `carve_zones` (exact zone names, as in `plan_trunk` and `plan_plane_vias`)
and `carve_zone_nets` (net names or patterns; `["*"]` is every copper zone,
named or not) declare zones crossable: a refill re-pours them around new
copper, so their saved fill is no obstacle to other nets in routing or in the
optimizer. Connectivity and the fanout still read the fill as saved. A rule
area, an unknown zone name and a net without a zone are refused before
anything starts; a rule area is a keepout under every one of these options.
`zones_are_obstacles: false` now means what its name says: every copper zone,
with a net or without, is crossable, in routing as well as in the optimizer
and the interim check it already reached. Its default (`true`) is unchanged.
Results add `refill`: `required`, the `crossable_zones` declared and the
`crossed_zones` the plan's copper comes within clearance of, with track and
via counts. Such a plan shorts to the saved fill until the zones are refilled.
A refill is required before DRC or fabrication, and `refill.note` and
`warnings` say so: refill, save and run DRC, because a pour carved around a
new track can leave a pad it used to join on a cut-off island. When
connections fail while undeclared fills lie on the routing layers, `warnings`
names those zones and these options.

This changes the default: a net with a copper zone is no longer routed as
tracks. Callers that relied on that must pass `plane_nets_as_tracks`, and must
read `warnings` and `plane_nets`, because the connections left to a plane are
not counted as failures. Callers that worked around the obstacles by deleting
outer-layer pours before a run can keep the pours and name them instead.

## Unreleased: a strict geometry refusal names its defects, and a route job lints its own plan

`apply_route_plan` under the default `geometry_check: strict` refused a plan
with only a count ("2 geometry defect(s) under geometry_check strict"). The
lint's findings were computed and then dropped, so the caller could not tell
which tracks to fix, and plans written by the native router itself were
refused this way.

The refusal is still `invalid_argument` on `routing_file`, and now carries
`geometry`: `total`, `by_kind`, `listed`, `defects` and `remedy`. Each defect
has its `kind` (`short_jog`, `hairpin`, `acute_bend`, `unsplit_t_junction`),
`net`, `layer`, `x`, `y`, a `detail` sentence and `tracks`: the plan tracks
involved, each by its 0-based `index` in the routing file's `tracks` array
with `from`, `to` and `length_mm`. New `max_listed` (default 50, at most
10000) bounds the list; `total` and `by_kind` always cover every defect, and a
`note` says when some are left out. The lint needs no board, so the refusal
now comes before KiCad is contacted and before the ledger path is checked. The
strict check itself is unchanged, and router output is not exempt.

`route_native_region` and a finished `start_native_route_job` now run that
same lint on the plan they write and report it as `plan_lint` (and
`fanout_plan_lint` for a separate fanout plan): `path`, `passes_strict`,
`total`, `by_kind`, at most 50 `defects` in the same shape, and the `remedy`
when it does not pass. A job's `report.json` holds the full list, and the
`plan` stage record counts them as `strict_lint_defects`. A caller therefore
knows before applying whether the plan will be refused, and for which tracks.
Existing fields are unchanged.

## Unreleased: the native router's report names the connections it left open

A finished native route job reported its failures only as counts in the route
stage record (`failed: {congestion, no_access, no_pin, unreachable}`). Which
pads were still unconnected could only be learned by applying the plan, saving
and reading KiCad's DRC.

The job report now carries `unrouted`: every connection still open with the
run's copper on the board, which is what KiCad's DRC reports as unconnected
once the plan is applied. Each entry has the net, the closest pads of the two
parts it would join (`from` / `to`: `reference`, `pad`, `position_mm`,
`layers`), their distance and a `reason`. The reason is the route stage's own
failure when it failed exactly that pad pair (`no_access` names the terminal
with no open grid node, `congestion` the connections it lost to);
`net_not_joined` with the net's failed tasks when the stage failed other pairs
of the net; or `cleared`, `off_reference`, `excluded_by_policy`,
`outside_scope`, `not_routed`. A connection no stage accounts for is
`unexplained`, never guessed.

`report.json` in the job directory holds the full list, and
`unrouted.route_failures` beside it holds the route stage's failed tasks as it
saw them. `get_native_route_job` and `route_native_region` list at most
`max_listed` (new, default 50) connections with `total`, `by_reason`, a
`reasons` legend and, for a job, `full_list` (the path of `report.json`). The
route stage's `failed` counts are unchanged. KiCad may draw its ratsnest line
to a track of the same part rather than to the part's nearest pad; the count
per net is the same.

## Unreleased: a via may sit inside an SMD pad that is named for it

`plan_tap_vias` and `build_route`'s `new_via` never put a via on an SMD pad of
its own net. For a large power pad boxed in by other nets' copper that left no
checked way to drop a via: the only site was inside the pad, and the fallback
was `add_via`, which checks nothing.

Both tools take `via_in_pad`, a list of SMD pads as `REFERENCE.NUMBER`. For a
named pad, a via of the pad's net may sit inside it when the via's copper lies
wholly inside the pad's copper; a via across the pad's edge is refused
(`via: partly outside the pad named for via-in-pad`). Every other check stays:
the via floor, clearance to other nets on every layer, hole to hole, hole
clearance, the board edge, rule areas, islands and keep-out boxes.

- `plan_tap_vias`: each name must be one of `pads`. A named pad's sites inside
  it are tried with the exits beside it, nearest the pad's copper centre first;
  such a site has no stub (`stub: null`) and `via_in_pad: true`. The reply
  echoes `via_in_pad` and counts `vias_in_pad`. Every site now carries
  `via_in_pad` (false for a via beside its pad).
- `build_route`: each name must be a pad of the route's net, and the call must
  place a `new_via`. Each entry of `new_vias` carries `in_pad`: the pad's name,
  or null.

A name that is not an SMD pad with a net, or whose copper the board model only
approximates, is refused (`invalid_argument`, field `via_in_pad`). Without the
argument nothing changes: no via enters an SMD pad.

An open via in a pad wicks solder away from the joint. Name a pad only when
the fabricator fills and caps its vias, or when that is acceptable for the
part.

## Unreleased: plane vias reach one named or chosen plane, and fill slits are copper

`plan_plane_vias` rejected nearly every site of a net that pours on several
layers (a ground plane on In1.Cu plus pours on F.Cu and B.Cu) with `via:
outside its own plane piece`. Two causes. KiCad saves a fill as one ring per
piece, each void joined to the outline by a zero-width slit, and the
containment test took those slits for the plane's edge, so a via whose disc
crossed one was refused although copper lies on both sides. And a site had to
lie inside the net's fill on every layer it pours on, which outer pours cut up
by pads and tracks rarely allow. Slits are now copper, and each net has one
target plane:

- New `plane_layer` (a copper layer) and `plane_zone` (an exact zone name)
  name it. Only nets with filled copper there are planned; a name that
  matches no filled copper is refused.
- Without them, a net's target is its inner layer with the most filled
  copper, else (a net on the outer layers only) its larger outer pour. A net
  on one layer is unchanged.
- The reply adds `planes`: per planned net its `layer`, `zones`, `pieces`,
  `chosen` (`named`, `only_layer`, `largest_inner_plane`,
  `largest_outer_pour`), `why` and `other_layers`.

A via must lie inside the target plane only. On the net's other layers a
through via lands in that pour or in a gap of it, and the refill joins or
clears it. A pad now counts as joined when copper ties it to the target plane:
a pad that only sits in a pour fragment on another layer, which the earlier
check took for joined, gets a via. To keep the earlier reading for such a
net, name the outer pour with `plane_layer`.

## Unreleased: `run_closed_board_edit` runs a closed-board tool on a board KiCad has open

A layout session alternates between tools that need the board open in KiCad
and tools that edit the saved file and refuse until it is closed (net classes,
design rules, the stackup, the closed-board paths of placement, flip, pad
fabrication properties and placed-footprint models). Each switch meant saving,
closing the editor by hand, calling the tool and opening the board again.

New tool `run_closed_board_edit` (`verification` toolset) does that around one
named tool:

```json
{ "board": "…/board.kicad_pcb", "tool": "set_design_rules",
  "arguments": { "min_clearance": 0.15 } }
```

It confirms over IPC that KiCad holds exactly this board, saves it (unsaved
editor changes are written to disk), sends the standalone PCB editor the same
close request its close button sends, waits until the process has exited and
KiCad has removed its own lock, runs `tool` through the normal dispatch,
starts the standalone PCB editor on the board again and waits until the board
answers over IPC. The result lists every step with its timing, `status`, the
nested tool's own result under `tool_result`, `editor_reopened` and, when the
user has something to do, `next_action`.

Nothing about the closed-board check changes: the nested tool has to prove the
board closed on its own evidence, exactly as in a direct call. The tool never
terminates a process and never removes a lock file.

| `status` | Meaning | `isError` |
|---|---|---|
| `complete` | The nested tool ran without error; the editor is as requested. | false |
| `complete_editor_not_reopened` | The edit stands; the editor could not be started or did not answer in time. `next_action` says what to do. | false |
| `tool_failed` | The nested tool returned an error (its `error` is this call's `error`). The editor was still reopened; see `editor_reopened`. | true |
| `board_state_unknown` | KiCad did not settle whether it holds the board (busy, timed out). Nothing was changed; the tool was not run. | true |
| `editor_not_closable` | KiCad holds the board, but the editor window could not be identified, or it is a window of the project manager. Nothing was changed. | true |
| `save_failed` | KiCad refused the save (busy, or showing a dialog). Nothing was changed. | true |
| `editor_not_closed` | The board was saved and the editor asked to close, but it is still open (for example behind a prompt, named in `message`) or its lock remains. Nothing was edited. | true |

The last four carry `error.kind: "plan_blocked"` with the status as the
reason.

Only tools whose registered board access has a closed-board file path may be
named: closed-only, live-preferred with file fallback, and apply-mode
dependent. `create_netclass`, `assign_net_to_class`,
`remove_netclass_patterns`, `set_design_rules` and `set_predefined_sizes` are
now registered as closed-only, which they always were in behaviour; the only
other effect is that the Claude `pre-pcb-closed` hook now also fires for them.
The nested tool's toolset must be loaded.

`reopen` is `if_was_open` (default), `always` or `never`. If KiCad does not
hold the board there is nothing to close and the tool is simply run. A dry run
and its apply are separate calls with a KiCad save between them; KiCad
normalises a file Konnect edited when it saves, so a revision from the dry run
can be stale by the apply. Use `reopen: "never"` on the dry run, apply
directly while the board is closed, and `reopen: "always"` on the last edit.

Limits. A PCB editor that is a window of the KiCad project manager is refused:
the project manager cannot be asked over IPC to open its editor again, and a
standalone editor started beside it is not reachable over IPC, so the board
could not be reopened after the edit. Quit KiCad and open the board in the
standalone PCB editor (`pcbnew <board>`), or close that editor window by hand
and call the tool directly. The
editor window is recognised by its English title, `<board> — PCB Editor`; with
a translated UI only a single standalone editor is accepted. Windows is tested
against KiCad 10.0.7. The Linux path (`wmctrl`, X11 or XWayland only) and the
macOS path (`osascript` quit of the standalone `pcbnew` application) are
implemented and untested. On Linux and macOS a second KiCad instance listens
on `api-<pid>.sock`; if the reopened editor ends up there, the result names
that endpoint, because the server resolves its IPC address once at startup.

## Unreleased: the project manager running without a PCB editor no longer blocks saved-file board edits

With only KiCad's project manager running, IPC answers but refuses
`GetOpenDocuments` as unhandled, because no PCB editor is registered at the
endpoint. Mutating board tools treated that like any other rejection: the
hybrid tools (`add_mounting_hole`, `place_component`, …) and every tool behind
the closed-board proof (`set_closed_board_stackup`, the closed-board placement,
pad-property and model paths, `update_pcb_from_schematic`'s closed backends)
refused until KiCad was quit entirely, although no editor held the board.

That answer now counts as "this endpoint holds no board", under the same rule
as an unreachable KiCad: the edit goes to the saved file only when KiCad's
sibling lock for this exact board (`~<board>.kicad_pcb.lck`) is absent. The
lock is what covers a standalone PCB editor the endpoint cannot speak for: a
`pcbnew` started while the project manager owns the IPC address holds its
board without being reachable. A lock present or uninspectable refuses with
`unsafe_file_fallback` (`kicad_lock_present` / `kicad_lock_unreadable`). A
board this server observed live earlier still needs KiCad's clean-close
evidence (its lock seen, then removed) and otherwise refuses with
`board_previously_observed_live`.

Results that disclose why a file edit was allowed gain a third value:
`fallback_reason.kind` and the closed-board `board_closure.evidence.kind` can
now be `no_pcb_editor_at_endpoint`, beside `transport_unreachable` and
`board_not_open`.

The file-only guard used by the project-file editors (`create_netclass`,
`assign_net_to_class`, `remove_netclass_patterns`, `set_design_rules`,
`set_predefined_sizes`) and by placement applies already let this state
through, with no lock check at all. It now applies the same rule, so those
tools newly refuse in two cases they used to edit through: a sibling lock
beside the board, and a board observed live earlier in the session without
clean-close evidence.

An endpoint whose build does not implement `GetOpenDocuments`
(`AS_UNIMPLEMENTED`) is unchanged: it says nothing about its editors and
mutating tools still refuse.

## Unreleased: reference designators can be placed by a planner

Moving each reference designator into clear space was done by hand: one
position worked out per footprint, then checked with DRC.

The `placement` toolset gains `plan_reference_designator_placement`. It reads
the saved board and writes nothing. For each footprint it tries the designator
beside the footprint's courtyard on each side in `positions` order (default
top, bottom, left, right), at each angle in `angles_deg` (default 0, then 90),
centred on that side and then flush with either end of it, `clearance_mm`
(default 0.15) away. A candidate is rejected when its text box touches a pad on
that face, another footprint's courtyard, other visible silkscreen text
(designators placed earlier in the plan included), footprint silkscreen
artwork, or comes within `edge_clearance_mm` (default 0.3) of the board edge.
The first candidate left is the placement. A designator with none is planned
hidden, or left where it is with `allow_hide: false`. A visible designator
that touches nothing where it is and keeps the edge clearance is kept
(`keep_clear_existing`, default true). Footprints are planned in natural
reference order, so the same saved board and options always give the same
plan.

The result reports every footprint's action (`placed`, `kept`, `hidden`,
`unplaced`), the chosen side, board coordinates and text box, and what each
rejected candidate touched. Its `fields` list, or the file named by
`plan_file`, is a request for `set_reference_field_presentations`, which
applies the whole plan with one dry run and one apply. No existing tool's
arguments change.

The text box is an estimate of the ink of KiCad's stroke font, fitted to KiCad
10.0.7; pads, courtyards and artwork are taken as their bounding boxes. Run
KiCad DRC on the applied board. A board open in KiCad is planned from its
saved file: save it first.

## Unreleased: reference designators can be hidden, and batched on an open board

`set_reference_field_presentations` could not change a Reference field's
visibility and refused a board open in KiCad, so hiding or moving designators
on an open board went through `edit_footprint_fields`: one footprint per call,
a dry run and an apply each.

Each member of `fields` (and `edit_component`'s `reference_field`) now accepts
`visible`: `false` hides the field, `true` shows it. Reports carry `visible`
beside the existing `hidden`. On a closed board the field's `(hide yes)` clause
is the fourth span the write may touch, placed after the field's `(layer …)`
as KiCad saves it; everything else stays byte for byte. A field hidden by an
older format's bare `hide` token is read as hidden but its visibility is not
rewritten: open and save the board in KiCad 10 first.

The batch tool now also serves a board KiCad holds open, where it used to
answer `board_open_in_kicad`. The dry run reads the live footprints and its
`revision` covers them and the request; apply sends every changed footprint in
one commit, which is one undo step, reads each back and reports
`source: "ipc"`, `saved: false`. Validation is still all or nothing. A live
footprint update re-creates pads without their fabrication property, so a batch
that would change a footprint carrying one, or one whose saved board and
library cannot be read to rule it out, is refused whole before anything is
sent, on the dry run too: save, close the board and repeat the request, where
the saved-file path keeps every pad clause. `edit_component`'s
`reference_field` remains closed-board only.

## Unreleased: the closed-board flip mirrors child zones and custom pads

The saved-file flip behind `flip_component` and a `layer` in
`set_component_placements` refused any footprint with a child zone, a custom
pad, or a pad carrying `(offset …)`, `(rect_delta …)`, `(chamfer_ratio …)` or
`(primitives …)`. A Tag-Connect header (via keepout) and a solder jumper
(custom pads) could therefore not change sides on a closed board. It now
mirrors them as KiCad 10.0.7's own flip does:

- a child zone's outline and fills are mirrored about the footprint's
  position in board coordinates and its layers exchanged; a filled zone whose
  layers change is saved as no longer filled, as KiCad saves it;
- a custom pad's primitives are mirrored in the pad's frame (an arc's start
  and end exchange), a pad offset and a trapezoid's `rect_delta` reverse in Y,
  chamfered corners exchange top and bottom, and per-side tenting exchanges
  front and back;
- inner copper layers named by a pad, graphic or zone are reversed by the
  board's stackup (`In1.Cu` and `In2.Cu` exchange on four layers);
- polygon arcs and `fp_curve` are mirrored.

What it still cannot mirror is refused, and the refusal names the footprint
and the pad clause or child: a custom `(padstack …)`, a non-empty
`(zone_layer_connections …)`, any other pad clause that tells the board's
sides apart, a text box, dimension, image, table or barcode inside the
footprint, a zone outline with an entry other than a vertex or arc, and a 3D
model the flip would have to move. The old messages `custom pads are not
supported by closed-board footprint flipping` and `pad geometry containing
(… ...) is not supported` are gone.

When several footprints in one `set_component_placements` batch cannot change
sides, the refusal lists every one with its reason instead of only the first.
A refusal for a single footprint now starts with its reference.

Setting a footprint to the rotation it already has no longer rewrites its
text angles; previously a field at 270 was turned to 90 even though nothing
rotated, which after a flip differed from KiCad.

Arguments and results are unchanged.

## Unreleased: saved-file footprint edits carry child zones in board coordinates

KiCad saves a placed footprint's child zone (the via keepout under a
Tag-Connect header, for example) in board coordinates, unlike its pads,
graphics and fields, which are relative to the footprint. Konnect's saved-file
paths copied the library outline as it was and moved only the root `(at …)`,
so on a closed board:

- `place_component` and `update_pcb_from_schematic` with
  `backend: "closed_initial"` wrote the zone around the board origin instead
  of at the footprint;
- `move_component`, `rotate_component` and `set_component_placements` left the
  zone where it was.

Each now moves every outline and fill point of every child zone with the
footprint, to the coordinates KiCad 10.0.7 saves for the same placement, move
or rotation. `closed_initial`'s readback holds each imported zone to the
library outline at the instance's position. A zone with a coordinate these
paths cannot account for (a Bezier outline entry, an unknown clause holding
points) refuses the edit and nothing is written. Arguments and results are
unchanged.

A board edited by an earlier Konnect may hold a child zone in the wrong place;
these paths move it with its footprint from wherever it is and do not correct
it.

## Unreleased: delete_zones works on a closed board and can select every zone

`delete_zones` required the board open in KiCad, while `add_zones` also writes
a closed board, and it had no way to select every pour. Removing the outer
pours before a router run and adding them back afterwards could not be done on
a saved board.

With no live KiCad on the board the tool now takes a saved-file path. It first
proves the board closed (KiCad unreachable or answering that the board is not
open, and no sibling lock), for a dry run too and again before the write; any
other answer is a refusal and the file is not touched. The selected zones are
cut from the file as whole blocks in one atomic write, and the persisted board
is read back: every byte outside the removed blocks is unchanged, the board
zones left are exactly the ones not selected, and the zones that belong to
footprints are the ones it had. A zone whose UUID is named elsewhere in the
board, such as a group's member list, is refused rather than left dangling.
Results carry `source: "file"`, `board_closure`, `fallback_reason`,
`footprint_zones_kept` and, for a write, `write`, `warning` and
`refilled: false`: the zones left keep their saved fills until KiCad refills
them.

New selectors, on both paths:

- `all: true` selects every copper zone of the board. It is given alone or
  with `kinds`, never with another filter.
- `uuids` selects by UUID. Every UUID must be a zone of the board itself, or
  the call is refused and nothing is deleted.
- `layers` is `layer` for several layers: a zone on any of them matches. Give
  one or the other.
- `kinds` restricts any selection to `copper`, `rule_area`, `teardrop` or
  `graphical` zones. Without it, `names`, `nets`, `layer`, `layers` and
  `uuids` match zones of every kind as before, and `all` matches copper zones
  only, so a rule area (keepout) is deleted by `all` only when `kinds` names
  `rule_area`.

Only zones of the board itself are candidates. A zone that belongs to a
footprint is never listed or deleted, and naming one in `uuids` refuses the
call. Each listed zone now also carries `uuid`, equal to `id`. Existing calls
on an open board behave as before; a call that used to fail because KiCad was
not running now plans against the saved file, still as a dry run unless
`dry_run` is false.

## Unreleased: JLCPCB part results and lookups agree on `lcsc_id`

`search_jlcpcb_parts` and `suggest_jlcpcb_alternatives` named a part's LCSC
number `lcsc`, while `get_jlcpcb_part` and `get_datasheet_url` take `lcsc_id`
and refuse an argument they do not declare, so a result's key could not be
passed to the lookup. `lcsc_id` is the name the naming conventions give an
LCSC part number and is canonical on both sides.

Every part result (search, suggestion and `get_jlcpcb_part`) now carries
`lcsc_id`, and keeps `lcsc` with the same value for callers that read it.
`get_jlcpcb_part` and `get_datasheet_url` accept `lcsc` as an alias of
`lcsc_id`. Giving both with different values is refused as an invalid `lcsc`
argument; the same value in both is accepted. `get_jlcpcb_part` no longer
lists `lcsc_id` as required in its schema, because either name satisfies it;
a call with neither is refused as an invalid `lcsc_id` argument. Existing
calls and existing readers of `lcsc` need no change.

## Unreleased: imported SVG artwork is mirrored on back layers, keeps its holes and reports skipped text

`import_svg_logo` placed artwork on a `B.*` layer exactly as on a front layer,
so it read backwards from the back of the board, while `add_board_graphics`
mirrors back-side text. New `mirror` (boolean) flips the artwork left-to-right
about the vertical centre line of its placement box (`x` to `x + width_mm`), so
it stays where it was placed. It defaults to true on a `B.*` layer and false on
any other. **This changes the default result on back layers:** a caller that
mirrored its SVG by hand before importing to `B.SilkS` must stop, or pass
`mirror: false`. The result carries `mirrored`, `mirror_source`
(`default_for_back_layer`, `default_for_front_layer` or `argument`) and a
`mirror_note` saying how the artwork reads, plus `x`, `y` and `height_mm`.

A filled shape with a hole was imported as two filled polygons, the hole
painted over. Each path is now resolved under its own `fill-rule`: with
`evenodd` a nested subpath is a hole, with `nonzero` it is one when wound
against its outline, and an island inside a hole is its own polygon. KiCad
stores a filled graphic polygon as a single outline, so each hole is joined to
its outline by a zero-width slit, the same shape KiCad writes itself.
`polygon_count` now counts outlines after holes are joined and `hole_count`
is new. A path whose subpaths cross each other cannot be resolved this way:
its subpaths are imported as separate filled outlines, as before, and the
result says so in `crossing_path_count` and `crossing_path_note`.

`<text>` was dropped without a word. It is still not imported, because turning
text into outlines depends on the fonts installed on the machine, but the
result now carries `skipped_text_element_count` and `skipped_text_note`, and an
SVG with no shape other than text is refused with `invalid_argument` on `svg`
instead of the previous unstructured error. Convert text to paths in the SVG
editor first.

Path coordinates now follow the SVG's `viewBox` and every enclosing `transform`.
They were read untransformed, so artwork drawn in a `viewBox` of a different
size than the SVG's `width`, or inside a transformed group, was imported at the
wrong size or place. Coordinates are rounded to the nanometre, and a subpath
that encloses no area (an open line) is no longer written as a polygon.

## Unreleased: placed-footprint 3D models can be edited on a closed board

`set_placed_footprint_models` required the board open in KiCad, and refused
every mutation of a footprint whose pads carry a fabrication property
(`pad_prop_heatsink`, `pad_prop_mechanical`, …) because the live update
re-creates its pads without it. There was no supported way to change such a
footprint's 3D models.

The tool now has a saved-file path, taken when KiCad does not serve the board.
It first proves the board closed (KiCad unreachable or answering that the board
is not open, and no sibling lock); any other answer is a refusal and the file
is not touched. `inspect` reads the footprint's `(model …)` blocks from the
saved file. `append`, `replace` and `remove` take the inspected
`expected_models_revision` as before and rewrite only that footprint's model
blocks in one atomic write: every byte outside the planned spans is checked
unchanged, the footprint's other clauses and its pad fabrication properties
are checked identical, and the persisted file is read back. Results carry
`source: "saved"`, `board_closure`, `pad_fabrication_properties` and, for a
write, `write`.

The live refusal for a footprint with pad fabrication properties now names this
path: save the board, close it in KiCad, and repeat the request. Arguments are
unchanged. A saved model entry with a legacy `(at …)` offset or a clause the
reader does not know is refused rather than rewritten.

## Unreleased: a missing Datasheet field is added; a replacement can drop orphaned no-connect flags

`edit_schematic_component` refused `datasheet` on a placed unit with no
Datasheet property, which instances copied from older sheets lack, so the link
stayed only on the library symbol. A missing Datasheet is now added, hidden as
KiCad places it, in the same write that updates the units that have one; the
change line reads `Datasheet → … (n updated, m added)`.

`replace_component` refuses while a no-connect flag sits on a pin the new
symbol lacks. New `drop_orphaned_no_connects` (default false) deletes such
flags in the same write instead, listing each in `no_connects_dropped` (UUID,
position, the pin it protected) with `no_connects_dropped_count`, and checks
the written file no longer has them. A flag that still protects another pin
follows that pin, and a duplicated pin still refuses. Without the option the
refusal is unchanged.

## Unreleased: sheet moves and sheet-pin edits judge junction dots; a split adds only a needed dot

`move_sheet`, `edit_sheet_pin` and `delete_sheet_pin` left junction dots as
they were, so a dot a sheet pin had justified stayed after the pin moved away
or was deleted, and the prune pass had to follow. Each now judges the dots at
the pins' old and new ends by KiCad's junction rule in the same write: a dot
the rule no longer calls for goes, and a sheet pin landing on one wire's span
gets the dot it needs to connect. Each response adds
`junctions_added_count`, `junctions_pruned_count` and
`junctions_pruned_uuids`; renaming or retyping a pin judges nothing. The
dot a component move adds where a pin lands mid-span is now added for a sheet
pin too.

`split_wire_at_point` always added a dot at the split. Two halves of one wire
meeting there are a straight join, two exits, and KiCad draws no dot, so the
dot now goes only where the rule calls for one: another wire ending there, or
a pin or sheet pin on the point. The response adds `junction_added`.

## Unreleased: edit a library symbol in place, and drag what moved pins leave

New: `edit_symbol` (`library`) edits a symbol in a `.kicad_sym` library
without deleting and re-creating it. Each pin edit names a pin by its current
`number` in a `unit` (1 by default, 0 for pins common to every unit) and
`body_style`, and sets any of `x`/`y` or `dx`/`dy` (library mm, Y up),
`orientation`, `length`, `new_name`, `new_number` and `electrical_type`. Each
rectangle edit names a rectangle by `unit` and `index` and sets `start`/`end`
or moves an edge (`move_top`, `move_bottom`, `move_left`, `move_right`). Only
the named tokens change; every other byte of the library is kept. The whole
request is checked first (each pin and rectangle found exactly once, no
edited pin sharing a number in its body style, a rectangle keeping its area),
nothing is written on a refusal, `dry_run` reports without writing, and the
written pins are read back.

`update_symbols_from_library` adds `drag_connections` (default false; it needs
`allow_pin_moves`). With `allow_pin_moves`, the response now adds
`pins_moved_on_instances` (reference, unit, pin, from, to) and `left_dangling`
(each moved pin end with the wires, labels and no-connect flags it left
behind). `drag_connections` carries them instead: a label or flag on the end
moves with it; a wire whose far end holds only labels moves whole with them
when its new place is clear; a wire lying along the move has its end slid;
any other wire, or an old end that something else still holds, gets an
orthogonal jog. The response then adds `dragged` (per pin, what was done),
`junctions_added_count` and `junctions_pruned_count`; dots at every point
touched are judged by KiCad's junction rule. A pin the library removed stays
in `left_dangling`. Without the new option nothing is dragged, as before.

## Unreleased: duplicate_sheet writes one instance path, renumbers and renames

A sheet's copy kept, on every symbol, the instance entry for the source
sheet's path beside the new one. KiCad ignored it, but it was cruft, and the
new entry took its reference from the `Reference` property rather than from
the source sheet's instance. Each copied symbol now carries exactly one
instance entry: the new sheet's path in this project, with the reference and
unit the symbol has on the source sheet (that path's entry, else its only
entry, else the `Reference` property), and its `Reference` property is set to
match. Entries for other projects or paths are dropped from the copy.
`patched_symbol_instances` counts the symbols rewritten; the response adds
`instance_path`.

New, both optional:

- `renumber: {from, to}`, two runs of digits, moves the copy's references into
  another block: a reference whose number starts with `from` has that part
  replaced by `to`, so 104 to 105 turns U10401 into U10501 and C10407 into
  C10507, every unit of a symbol together. Power and other `#` references keep
  their names. A reference outside the block (`renumber.from`), or a new one
  that any sheet of the design already uses (`renumber.to`, naming each clash
  and its sheet), refuses the whole duplicate before anything is written. The
  response adds `renumbered_count` and `renumbered_references` (from, to).
- `label_substitutions: [{from, to}]` replaces, in order, every occurrence of
  each `from` in the text of every local, global and hierarchical label in the
  copy. Only the text changes. The response adds `substituted_label_count` and
  `label_substitutions` (kind, UUID, position, from, to).

Unchanged limitations: the parent must be the root sheet for the instance
path to be right, a sheet nested inside the copied one is not re-pathed, and
the new sheet block has no sheet pins.

## Unreleased: labels listed with their UUIDs

`list_schematic_labels` returned each label's net, type, position and
rotation, but no UUID, so a label it listed could not be passed to
`batch_delete`, and `delete_schematic_net_label` takes one label per call.
Each entry now adds `uuid`, `kind` (the S-expression tag: `label`,
`global_label` or `hierarchical_label`), `justify` (the words the file writes,
null when it writes none) and, for a label that has one, `shape`. `net`,
`type`, `x`, `y` and `rotation` are unchanged. `batch_delete` already deleted
labels of every kind by UUID; it is now tested with UUIDs taken from the
listing.

`batch_rotate_labels` counted every requested label in `rotated`, including
one it could not find, and dropped the error. `rotated` now counts only the
labels rotated, and the response adds `failed_count` and `errors` (each with
the item's index, net, position and message). A label not found is left as it
was; the labels found are still rotated, one write each, as before.

## Unreleased: label orientation and shape for the connect tools, and a pin-to-net map

`connect_to_net` and `batch_connect_to_net` add three options, each omitted by
default with the old result:

- `label_orientation`: `horizontal` (default, as before) or `along_stub`,
  which turns a label on a stub going up to 90 and one going down to 270, so
  it reads away from the pin and labels on neighbouring top or bottom pins no
  longer overlap. On a left or right stub the two are the same.
- `shape`, for a global or hierarchical label: `input` (default, as before),
  `output`, `bidirectional`, `tri_state`, `passive`, or `from_pin` (input and
  power input give input; output, power output, open collector and open
  emitter give output; bidirectional and tri-state their own; anything else
  passive). A shape for a net label is refused rather than ignored.
- `label_type` accepts `hierarchical_label` beside `net_label` and
  `global_label`.

`batch_connect_to_net` items accept their own `net`, `label_type`, `shape` and
`label_orientation`, overriding the call's, so a sheet's pin-to-net map goes in
one call; `net_name` may then be left out. Every item is now read, resolved and
checked before anything is written, and one wrong item refuses the whole
call: before, an unresolvable pin was listed in `errors` and the other pins
were still written. The refusal is an `invalid_argument` naming the first bad
field (such as `pins[3].pin_number`), with `written: false` and a `results`
entry per item (`valid` or `refused`, with its field and reason). Also
refused: a pin, or its label's spot, already on a net of another name, and two
items putting different nets on one spot, since each would join two nets.
`errors` stays in a successful response, now always empty.

Junction dots for the stubs both tools draw follow KiCad's rule for drawn
wiring: the candidates are each stub's ends and every wire end, pin or sheet
pin on its span, and a dot goes where three or more exits meet. A stub leaving
a pin that a wire already ends on now gets the dot KiCad would add there; a
stub crossing another wire's span never does; and a missing dot at an
unrelated T elsewhere on the sheet is no longer added as a side effect.

Response fields are only added. `connect_to_net` adds `label_type`,
`label_orientation`, `junctions_added` and, for a global or hierarchical label,
`label.shape`. `batch_connect_to_net` keeps its keys exactly in the default
placement (net labels on the pins, `direction` auto, no per-pin options); with
a stub, a direction or any label option, each entry also carries `net`,
`label.type`, `label.shape` when there is one and `label_orientation`, and the
response `label_orientation`, `junctions_added_count` and `junctions_added`.
`net` in the response is null when the call named no net of its own.

## Unreleased: the design-wide net tools judge rails by KiCad's power rule

`plan_sheet_removal`, `find_undriven_nets` and `get_net_members` share one
drive model. It reached a rail through its pull-ups: with PT_A_VCCIO's only
source removed, the rail was reported `driven_through_series` because a 10 kΩ
pull-up led to a chip select that a buffer drives through a series resistor,
and the six VCC pins it powers were not flagged.

A net with a power-input pin is now a rail, and so is one with a power-output
pin, a PWR_FLAG or a power symbol. As in KiCad's ERC, only a power-output pin
or a PWR_FLAG on a rail drives it; a logic pin tied to it does not, and a
rail's `sources` list only its power-output pins. A rail is also
`driven_through_series` when a series path reaches another driven rail: through
links (inductor, ferrite, fuse, jumper, net tie, or a resistor whose value
reads zero ohms), or through a resistor, when the drive adds `resistive: true`
and `through_resistors`. A path between rails passes only filter nodes (nets
of passive pins of simple and series parts), and a ground feeds only a
ground, so a pull-up that reaches a logic output, or a bleed resistor to
ground, never supplies a rail. A rail with a connector or a part's passive pin
on it, or with one or a logic output linked to it, is `indeterminate`: before,
a connector made a rail `external`. Any other rail is `undriven`, a dead rail,
and its `level_after` reads `no supply`.

Other nets keep their rules, except that a path now ends at every rail,
driven or not: before, a dead rail was walked through, so an input pulled up
to it could be called driven by whatever another pull-up on the rail reached.
A pull-up to a rail fed through series parts still reports the source behind
it, with the rail's own feed appended to `via`.

New fields, none renamed or removed: the drive object adds `rail` (on rails
only) and, for a resistive feed, `resistive` and `through_resistors`.
`plan_sheet_removal` adds `findings.dead_rails` (each rail that loses its
supply, with its lost sources and every power-input pin it strands: reference,
pin, pin name, sheet file and sheet path) and
`findings.rails_fed_only_through_resistors`, and its remainder summaries add
`rail`, `resistive` and `through_resistors`. `find_undriven_nets` adds
`dead_rail_count`, `rails_fed_through_resistors` with its count, and `rail` and
`power_in_pins` on each dead rail in `undriven_nets`.

On DB2 as of 2026-11-08, the intact design changes only PT_A_LOAD_FEED and
PT_B_LOAD_FEED (`external` to `indeterminate`, matching KiCad's
`power_pin_not_driven` on U10401 and U10501 VBATT). Removing sheets 18, 19, 25,
27, 28 and 29 now reports PT_A_VCCIO and PT_B_VCCIO as dead rails.

## Unreleased: junction dots follow KiCad's junction rule

Deleting or moving wires, components and sheets re-judges the junction dots
they touched by KiCad's own rule: a dot is needed where three or more distinct
exits meet. A wire ending at the dot is one exit, a wire running through it is
two, and each symbol unit and sheet pin there is one more; labels and
no-connect flags are not exits. Before, a dot stayed whenever two wires were
still under it, or one wire and a pin, so a corner, a straight join or a wire
ending on a pin kept a stray dot. That dot counted as a connection for
`find_orphan_items` and `validate_wire_connections`, hiding a dangling end, and
joined any wire later drawn through it. Such dots are now removed in the same
write and counted in the existing `junctions_pruned_count`.

`batch_delete` now also re-judges the dots on wires and sheets it deletes by
UUID; it used to prune none of them. A junction named in its `uuids` is
reported in `deleted_item_uuids` and no longer also in
`junctions_pruned_uuids`. `delete_sheet` re-judges the dots on the sheet's pins
and adds `junctions_pruned_count` and `junctions_pruned_uuids`. No field was
renamed or removed.

New: `list_schematic_junctions` (`sch_analysis`) lists every dot with its UUID,
what meets it and KiCad's verdict (`needed`, `unneeded`, `duplicate`,
`not_judged`), and `prune_schematic_junctions` (`sch_batch`) removes a sheet's
unneeded and duplicate dots in one write, with `dry_run`. Dots touching a bus
or bus entry are left alone throughout, and so are dots whose verdict could
depend on a symbol with unresolved library pins.

## Unreleased: per-file net queries say when they cover one file

`get_net_components`, `get_net_connections`, `get_net_connectivity`,
`find_single_pin_nets` and `export_netlist_summary` read only the file they are
given. Asked on a root sheet about a global rail, `get_net_components` answered
`{"components": []}` with nothing to say the rail's eight pins were on other
sheets. Each now adds a `coverage` object when its answer cannot be the whole
design's: `scope` (`this_file_only`), `file`, and `reasons`, any of
`sheet_has_child_sheets`, `named_by_global_label`, `named_by_power_symbol`,
`named_by_hierarchical_label`, and — for the tools that take a `net` —
`not_named_on_this_sheet`. An answer that is complete, such as a local net on
a leaf sheet, carries no `coverage` and reads exactly as before. No field was
renamed or removed. The design-wide answer is the new `get_net_members`.

## Unreleased: closed-board footprint graphics and pad fabrication properties

KiCad 10's typed API reaches a placed footprint's artwork and pads only by
sending the whole footprint back, which re-creates its pads without their
fabrication property, and it has no field to set one. Three closed-board paths
fill the gap.

`set_pad_fabrication_properties` (new, `pcb_fields`, `ClosedBoardOnly`)
sets placed pads' `(property pad_prop_…)` in the saved file: `references`
copies each pad's property from its library pad of the same number (all
library pads of a number agreeing, or matched in order), and `pads` sets named
pads (`none` clears). It requires KiCad provably not to hold the board, even for
the dry run (the default), which lists each changed pad's before, after and
UUID and returns a `revision` covering the board bytes, the request and each
library file; apply repeats it. The write changes only each changed pad's
property clause, inserted before `(layers …)` as KiCad writes it, and every
touched footprint's pads are read back. `update_footprints_from_library`'s
refusal of a library pad property now names this tool.

`edit_board_footprint_graphic` no longer requires `points`: it takes `points`
or `delete: true`. `points` follows `list_board_footprint_graphics`' order for
each kind (polygon vertices, segment start/end, arc start/mid/end, circle centre
and a point on it, rectangle corners). Live, it edits polygons, segments, arcs
and circles and deletes any item, then reads the footprint back from KiCad; the
pad-property guard still refuses those footprints live, now naming the closed
path. With no KiCad holding the board (board access
`LivePreferredWithFallback`, was `LiveOnly`) it edits the saved file: only the
item's point clauses change, or its block and line are cut, so pad properties
and every other byte stay; it adds `dry_run` and an optional
`expected_revision`, and refuses an arc-edged polygon, a Bezier and, for
delete, an item named elsewhere such as a group member. `dry_run` or
`expected_revision` on a live board is refused (`dry_run_requires_closed_board`).

`list_board_footprint_graphics` reads the saved file when no KiCad holds the
board, or always with `source: "saved"`, and reports `source`. Saved items add
`stroke_width_mm` and, when not editable, `not_editable_reason`; `editable` now
also covers segments, arcs and circles live, and rectangles saved.

## Unreleased: closed-board pad net sync for footprints with pad fabrication properties

`update_pcb_from_schematic` accepts `backend: "closed_pad_nets"`. The live
backend refuses to update a footprint whose saved or library pads carry a
fabrication property (`fabrication_property_rebuild_refused`), because KiCad 10
re-creates the pads of a footprint sent back through `UpdateItems` without it.
That left no Konnect path for a pin swap on a placed, routed BGA.

`closed_pad_nets` plans from the saved board with the live planner's rules,
including `accept_pad_net_changes` and its touching-copper check, made here
against the saved tracks, arcs and vias (a pad the saved-board loader does not
read counts as unknown, never as untouched). Like `closed_initial`, it requires
KiCad provably not to hold the board for the dry run and the apply, and the
apply repeats the dry run's `plan_revision`, which covers the board bytes, the
netlist and the acceptance list. The write is one atomic replace that changes
only each planned pad's `(net "…")` clause; the persisted board is read back
and every footprint's pad nets and pad fabrication-property count are checked
against the plan.

Anything else the schematic implies is refused: an added footprint, a reference,
value, DNP or schematic-link change, a pad gaining or losing its net clause, or
a board not in KiCad 10's names-in-place net format. The response adds
`backend`, `closure`, `changes` (reference, footprint UUID, pad, from, to),
`refill_needed` and `write`. There is no KiCad undo step: reopen the board,
refill zones and run DRC afterwards. The live refusal's message now names this
backend for pad-net-only updates. The other backends are unchanged.

## Unreleased: pad clearance and mask/paste margins, DRC rule filters

**Pad clearance and mask/paste margins.** A footprint pad's `(clearance mm)`,
`(solder_mask_margin mm)`, `(solder_paste_margin mm)` and
`(solder_paste_margin_ratio ratio)` were refused by name, so `place_component`
could not place any stock `Fiducial:` footprint. They are now carried: the
clearance as `Pad.copper_clearance_override`, the mask and paste values as
`PadStack.front_outer_layers` / `back_outer_layers` overrides (the same values
on both, since KiCad keeps one margin per pad). An unwritten clause stays
unset and inherits. A repeated clause, a non-number, a non-finite value, a
negative clearance or a paste ratio outside -1 to 1 is refused. In
`konnect-ipc`, `IpcPadDefinition` gains `margins: IpcPadMargins` (all `None`
by default).

**DRC rule filters.** `run_drc` and `get_drc_violations` accept `rules` (only
these rule keys) and `exclude_rules` (leave these out), applied after the
severity floor; a value that is not an array of strings is refused. Both
return `by_rule`, every selected finding counted by rule key and severity,
plus `shown` and `truncated`. `get_drc_violations` accepts `limit` (default:
list every match, as before); `limit: 0` returns the counts only. `run_drc`'s
`limit` keeps its default of 50 and now also accepts 0.

## Unreleased: closed-board stackup and Reference-field edits, compact readers

`get_board_stackup` accepts `source` (`live`, the default; or `saved`). The live
answer no longer reports a value KiCad did not serialize as a protobuf default:
KiCad 10.0.4 sends no finish, impedance or edge message, no layer `enabled` flag
and no dielectric sub-layers, so `finish`, `impedance_controlled`,
`edge_connector`, `has_edge_plating`, each layer's `enabled`, and — when those
are unknown — `copper_layer_count` and `board_thickness_mm` are `null`, a
dielectric's `thickness_mm` and `sublayers` are `null` (with
`first_sublayer_thickness_mm`), and findings say `not_reported` instead of
`missing` or `mismatch`. New keys: `copper_entry_count`, `unobserved_fields`,
`live_answer_complete`, `partial_answer_note`. A complete KiCad 10.0.6 answer
reads as before. `source: "saved"` reads the saved `(setup (stackup …))` and
`(general (thickness …))` (`nominal_board_thickness_mm`, distinct from the stack
sum `board_thickness_mm`), reports `stackup_defined`, `unrecognized_clauses` and
`layer_table_copper_count`, and marks the answer as excluding unsaved editor
state. There is still no automatic file fallback. In `konnect-ipc`,
`IpcBoardStackup`'s finish, impedance and edge fields and `IpcStackupLayer.enabled`
are now `Option`, and a `BSDT_UNKNOWN` dielectric type is `None`.

The `pcb_board` toolset adds `set_closed_board_stackup`, a dry-run-first,
revision-checked edit of the saved stackup of a board KiCad provably does not
hold (closure and sibling lock re-proven before the write). Only the stackup span
and, when `nominal_board_thickness_mm` is given, the nominal-thickness span
change.

The `placement` toolset adds `set_reference_field_presentations`, a batch,
revision-checked closed-board edit of Reference-field position, angle, width,
height and stroke. `edit_component` accepts `reference_field` for one field;
an empty object inspects it. Combining `value`, `attributes` and
`reference_field` is refused.

`get_component_pads` accepts `detail: "connectivity"` and the exact filters
`pad_numbers` and `nets`; without them the response is unchanged.
`get_component_list` accepts `references` and `source` (`live`, the default, or
`saved`) and now reports each footprint's `uuid`. `set_component_placements`
accepts an optional per-placement `layer` (`F.Cu`/`B.Cu`) on a closed board
only. `get_board_stackup` and `get_component_list` are now classified
live-preferred rather than live-only, since each has an explicit saved read.

## Unreleased: schematic BOM inclusion and saved footprint attributes

`edit_schematic_component` accepts a boolean `in_bom`, applied to every placed
unit through the existing verified schematic command path. Readback checks the
requested flag before commit and after persistence. Getters expose in_bom,
on_board and dnp on the anchor and each placed unit. BOM inclusion remains
independent of PCB inclusion; no pin, wire, UUID or other flag is rewritten.

`edit_component` accepts an attributes object with optional boolean board_only,
exclude_from_bom and exclude_from_pos_files entries. This branch requires the
exact board closed, refuses remaining locks and uncertain live observations,
and edits only the saved attribute clause with atomic revision checking and
exact persisted readback. Unknown existing attributes and every other clause
are preserved. An empty object inspects saved attributes without writing.
Value edits keep the existing live path; combining value and attributes is
refused before mutation. Board-access classification is now mode-dependent.

## Unreleased: complete PCB inclusion and compact inspection

Schematic-to-PCB sync uses the schematic's on-board flag independently of its
BOM flag. An on-board test point excluded from the BOM still gets its footprint;
an excluded-from-BOM symbol with no footprint still reports its missing assignment.
DNP behavior is unchanged. Schematic files and BOM flags are not rewritten.

For large designs, pass `response_detail: "summary"` to `update_pcb_from_schematic`.
It retains every diagnostic, count, plan revision, property-preservation fact,
parking result and write/readback outcome. It omits per-instance changes and
input-file inventories, explicitly reporting their counts. The default remains
the full response; presentation does not change the plan or its revision.

`get_component_pads` accepts `detail: "fabrication"` to return every pad number
and fabrication property with the same source and observability facts, omitting
geometry. This keeps large BGA reads within agent response limits. Full geometry
remains the default; a live property remains unobservable, never absent.

## Unreleased: closed-board initial import, bounded parking and pad fabrication-property guards (minor release)

`update_pcb_from_schematic` accepts `backend` (`live`, the default, unchanged;
or `closed_initial`). `closed_initial` imports every schematic footprint into a
board KiCad provably does not hold — the live write gate must classify the
board as not held and KiCad's sibling lock must be absent, for the dry run as
well as the apply — by copying each resolved library footprint's complete text:
pad fabrication properties, padstacks and margins, custom pads, graphics,
properties, models, net ties and groups. Only instance clauses change: the full
library identifier, a root UUID and remapped child UUIDs and group members
(derived deterministically from the plan's inputs, unique across instances and
the board), reference and value, `path`/`sheetname`/`sheetfile`, the schematic's
DNP, pad nets (every pad with a connected number; unnumbered pads never), and
schematic fields (an existing library property takes the schematic's text; an
absent one is added hidden on `F.Fab`; empty and `~` values, `Footprint`,
`Reference` and `Value` are not copied). Library-only `version`, `generator`
and `generator_version` clauses are removed. A KiCad 10 board gets pad net
names; a board with a numbered net table gets the next codes.

It is an initial import only: a board with a linked footprint, a footprint the
schematic already names, a netted pad, or any track, arc, via or zone is
refused, as is any source conflict — an unresolved or unreadable library, a
missing connected pad, an invalid or duplicate library identity, a dangling
group member, or a library format KiCad would read differently at the board's
format version. One conflict refuses the whole import. The revision covers the
board, every saved hierarchy file, every resolved library file, the netlist's
design sections (not its export date) and the backend version, and all inputs
are re-read before the single `write_atomic_if_unchanged`. The planned and the
persisted board are both read back against the plan. The response adds
`backend`, `board_closure`, `inputs`, `report` (net table, preserved board-only
footprints, instances, pad fabrication properties, parking, readback) and
`write`. Native reopen and DRC remain required; there is no KiCad undo step.

**Changed behaviour (both backends):** additions are parked in a bounded,
non-overlapping shelf region to the right of the board, sized from each
footprint's conservative extent, instead of one unbounded column; a plan whose
parking region would leave ±2000 mm is a `parking_extent_out_of_range`
conflict. The response adds `parking`. The tool's board-access class is now
`ApplyModeDependent`.

**Pad fabrication-property guard.** KiCad 10's `Pad` protobuf has no
fabrication-property field and `FOOTPRINT::Deserialize` re-creates pads from it,
so a live whole-footprint update drops the property. `move_component`,
`rotate_component`, `set_component_placements`, `edit_component` (value),
`align_components`, `edit_board_footprint_graphic`,
`set_placed_footprint_models`, `update_footprints_from_library` and the live
backend's schematic updates now refuse, before anything is sent, any target
whose saved-board copy or library footprint carries a pad fabrication property,
or for which neither can be read (`plan_blocked`, or a
`fabrication_property_rebuild_refused` diagnostic). Batches stay all or nothing.
The closed-board file paths of the placement tools are unchanged and keep every
pad clause. Not covered: `repair_corrupted_footprints`, `duplicate_component`.

`get_component_pads` accepts `source` (`auto`, the default, unchanged; or
`saved`, which reads the saved file even while KiCad holds the board). Saved
reads add each pad's `fabrication_property` (`"none"` when absent); live reads
add `fabrication_property: null` and `pad_fabrication_properties.status:
"unobservable_via_live_typed_api"`.

## Unreleased: normalize redundant custom-pad polygon closing points

`edit_footprint_pad` accepts `normalize_polygon_closures: true`. It removes
only trailing points equal to the first point of a straight-edge custom-pad
polygon. Every retained coordinate, pad attribute, other primitive and other
file byte is preserved. This removes zero-length closing edges so the library
and KiCad API use the same closed-polygon representation. The option cannot be
combined with other pad edits, rejects curves and invalid coordinates, and
uses the existing revision-aware atomic writer. The response reports
`normalized_closing_points`; repeating the operation removes zero points.

## Unreleased: custom-shape pads are placed with their exact primitives (minor release)

`place_component`, `update_pcb_from_schematic` and every other caller of the
typed footprint builder now carry a `custom` pad: its anchor (`circle` or
`rect`) and its primitives, pad-local, in `PadStackLayer.custom_anchor_shape`
and `custom_shapes`. Supported primitives are `gr_poly` (straight edges),
`gr_rect`, `gr_circle`, `gr_line` and `gr_arc`, each with an explicit width
(and fill for the closed shapes). A footprint that previously failed with
`unsupported_library_footprint` because it had custom pads now plans and
applies when every custom pad uses only that subset.

Still refused, with `unsupported_library_footprint` naming the pad and the
clause: `(clearance convexhull)` (the API has no field for it), polygon `arc`
edges, bezier (`gr_curve`), annotation (`gr_bbox`, `gr_vector`), rounded
rectangles, missing `(options …)`/anchor/width/fill, non-finite or degenerate
geometry, and unknown clauses. Back-side library refresh refuses custom pads.

**Changed behaviour:** a pad shape the builder does not know is refused instead
of being sent as a rectangle. `update_pcb_from_schematic` now fails an apply
whose readback lost or changed custom-pad layers, rotation, anchor or
primitives, as it already did for a gained pad. Millimetre values are rounded
to the nearest nanometre rather than truncated.

`get_component_pads` adds three optional fields to a `custom` entry of
`copper_layers`: `custom_anchor_shape`, `custom_primitives` (pad-local mm,
tagged by `kind`) and `custom_primitives_unreadable` (why primitives could not
be described). Ordinary entries are unchanged.

**Library data and pad zone connections.** `place_component` (and
`add_mounting_hole` when it places the library footprint) now sends the
library's instance attributes (mounting style and exclusion flags), its
description and keywords, and every 3D model with its offset, scale, rotation,
opacity and visibility, as `update_pcb_from_schematic` already did. A footprint
whose `(attr …)` or `(model …)` the shared reader refuses is refused instead of
placed without them. Inline geometry is unchanged.

A pad's `(zone_connect N)` (`-1` inherited, `0` none, `1` thermal, `2` solid,
`3` PTH thermal) is sent as `PadStack.zone_settings.zone_connection`; a pad
without it is sent as inherited (see the thermal settings below). Another value, a repeated
clause or a non-integer is refused. `update_pcb_from_schematic` fails an apply
whose readback changed any pad's zone connection. `update_footprints_from_library`
now refreshes front-side custom pads and `zone_connect`; it still refuses a
back-side custom pad and everything listed above.

**Pad thermal settings.** A pad's `(thermal_bridge_width mm)` (or legacy
`(thermal_width mm)`), `(thermal_gap mm)` and `(thermal_bridge_angle deg)` are
now carried as `PadStack.zone_settings.thermal_spokes` (`width`, `gap`,
`angle`). An unwritten width or gap stays unset (it inherits) and an explicit
`0` stays an explicit zero. Every footprint-file pad is now sent with its
spoke angle, because KiCad 10's file parser always sets one: the written
value, or 45° for a circle or circle-anchored custom pad (90° for the latter
in files of format 20211014 or older) and 90° otherwise. Without it, KiCad's
API would hold its own shape default, which is 45° for every custom pad, so a
rect-anchored custom pad would not match its library. A pad without
`zone_connect` but with thermal settings is sent as `inherited`. A repeated
clause, a value that is not one bare number, a non-finite value, a negative
or out-of-range width or gap, and spokes without an angle are refused before
anything is created. `update_pcb_from_schematic` fails an apply whose readback
changed any pad's thermal settings. `update_footprints_from_library` compares
them exactly, filling in only KiCad's own default for a stack sent without
zone settings.

`get_component_pads` and `get_footprint_info` (`include_pads`) add `thermal`
(`spoke_width` and `gap` in mm when set, `spoke_angle` in degrees) and
`thermal_spoke_angle_explicit` (whether a footprint file wrote the angle;
`null` for a live pad).

**Refresh pad diagnostics.** When `update_footprints_from_library` plans a
`pads` change, the change now carries `pad_differences`: one entry per pad and
typed field (for example `pad_stack.zone_settings.thermal_spokes.angle_degrees`
or `pad_stack.copper_layers[0].custom_shapes[0].polygon[0].outline.vertex_count`)
with the library value as `expected` and the board value as `observed`. A
polygon reports its vertex count and its first differing vertex, not every
coordinate; at most 64 entries are listed and `pad_differences_omitted` counts
the rest. A field the diff does not name is still reported as `unclassified`.
Entries the plan does not count carry `ignored_by_plan` with the reason. An
explicit closing polygon vertex that KiCad's API drops is one: re-applying
cannot keep it, but KiCad's file parser keeps it and its native library-parity
check compares vertex counts, so it can still cause `lib_footprint_mismatch`.
On an unchanged footprint such entries appear in the new top-level
`pad_parity_notes`, which never affects `status`, `coverage` or the plan
revision. The pad comparison now also ignores what KiCad assigns itself on
custom-pad primitives (KIID, net, read-only parent, an unset lock state, a zero
rectangle corner radius), so a freshly placed custom pad is no longer planned
as changed for those alone.

**Changed behaviour:** every typed placement path now refuses a pad clause it
has no field for, naming the pad and clause, instead of dropping it: a pad
`(property …)` such as `pad_prop_heatsink`, mask/paste margins, clearance
overrides, chamfers, `rect_delta`, a drill `(offset …)`,
`(remove_unused_layers yes)`, `(padstack …)` and pad flags such as `locked`.
KiCad 10's stock `Texas_RJE0020A` and `VQFN-20-1EP_3x3mm` footprints carry
`(property pad_prop_heatsink)` on their exposed pad, so they are refused again
for that clause alone.

`get_component_pads` and `get_footprint_info` (`include_pads`) add two optional
pad-level fields: `corner_rounding_ratio`, reported even for a pad without
copper (a paste-only aperture), and `zone_connection` (`inherited`, `none`,
`thermal`, `solid` or `pth_thermal`). A footprint file pad without the clause
reads as `inherited`; a live pad whose stack reports no zone settings omits it.

## Unreleased: omitted rectangular symbol pin coordinates are distributed (patch release)

`create_symbol` no longer places every coordinate-less rectangular-unit pin at
one point. On each angle-selected edge (left by default), omitted `y` values
for left/right pins or omitted `x` values for top/bottom pins are spaced at
2.54 mm pitch in input order. Supplied edge-axis coordinates are preserved and
automatic slots avoid them. Repeated physical pin numbers share an automatic
slot on the same edge, preserving intentional graphical stacks.

This shared rectangle behavior applies to `pins`, `units[].pins`, and a glyph
that falls back to a rectangle. Existing body sizing can still move the other
coordinate outward to meet the body; use the returned resolved pin coordinates
for wiring. Custom `graphics` still require explicit coordinates and glyphs
that fit retain their established layout. Tool schemas and response shapes are
unchanged; this does not infer electrical pin roles or redesign a supplied layout.

## Unreleased: project-file writers refuse while KiCad holds the board (patch release)

`set_design_rules`, `create_netclass` and `assign_net_to_class` edit the
board's sibling `.kicad_pro`. When KiCad saves a board it holds, it rewrites
that file from its own copy. So an edit made while KiCad held the board was
reported as a success and then reverted on KiCad's next save, with no warning.
On KiCad 10.0.5, all three values went back as soon as `run_drc` with
`sync_live_board` saved the board.

All three tools now run the check `set_predefined_sizes` already runs. While
KiCad holds the board, they refuse and leave the project file untouched. The
check comes before the file is read as well as before it is written, so a call
that would change nothing is refused too: while KiCad holds the board, the file
can be older than what KiCad holds. Close the board in KiCad, or make the
change there, and retry. A KiCad that holds a different board, or none, does
not affect these tools. Response shapes are unchanged (#791).

## Unreleased: `get_board_extents` names what KiCad will not list, and measures text boxes (minor release)

KiCad 10 will not list tables or generators through `GetItems`; it answers
`AS_BAD_REQUEST`. The live read used to skip both without a word, so an answer
read as complete bounds when it was not. It now asks for both on every read and
adds `unavailable_item_classes`, one entry per class it could not measure:

- `{"class": "tables", "reason": "refused", "kiapi_status": "AS_BAD_REQUEST",
  "message": "…"}` carries KiCad's own answer;
- `{"class": …, "reason": "undecodable", "listed_count": n}` is for a KiCad that
  does list a class the bundled protocol has no message for, so the items
  cannot be measured.

A class that Konnect does measure, if KiCad refuses it the same way, is now
named there too, and the rest of the read still answers. It used to fail the
whole read. Any other failure still fails the read. A saved-file answer
carries `unavailable_item_classes: []`, since it lists every item and names
what it cannot measure in `unmeasured_item_counts`.

The saved file now measures text boxes, as KiCad does: their corners, or the
four `pts` KiCad writes for a turned box, plus half the stroke width whether or
not the border is drawn. Text overflowing the box does not count. Board text
boxes move from `unmeasured_item_counts` to `measured_item_counts`
(`text_boxes`). Footprint text boxes count toward their footprint's box, except
on `Cmts.User`, `Dwgs.User`, `Eco1.User`, `Eco2.User` or a private layer, and
`footprint_text_boxes` is gone from `unmeasured_item_counts`. A saved-file
extent can therefore grow where a board has text boxes.

A footprint point or a via layer whose `size` is present but unreadable is now
skipped and counted in `skipped_item_count`. The point used to take the 1 mm
default, and the via used to keep its base diameter (#688).

## Unreleased: `update_pcb_from_schematic` places footprints with their library data (patch release)

Footprints that `update_pcb_from_schematic` added used to reach the board with
only their pads, drawings and Reference/Value fields. Everything else the library
footprint carries was left at its default:

- the mounting style (`smd`, `through_hole`) and exclusion flags from `(attr …)`;
- the description and keywords;
- every 3D model.

As a result, KiCad treated each synced part as unspecified. `export_3d` with its
default arguments left all of them out of the STEP, and KiCad's DRC flagged each
one as `lib_footprint_mismatch`.

A footprint the sync adds now carries all of these from its library. DNP still
comes from the schematic, overriding a library `dnp`, as in KiCad's own Update
PCB from Schematic.

The post-apply readback also checks each footprint's instance attributes and 3D
model files against what was sent. The attributes are the mounting style,
`board_only`, `exclude_from_pos_files`, `exclude_from_bom`,
`allow_missing_courtyard`, `allow_soldermask_bridges` and `dnp` (DNP as finally
sent, after the schematic's override). A difference is reported in `diagnostics`
as `board_readback_differs`, the same way a changed drawing count is reported.

`update_footprints_from_library` uses the same readers, so it now accepts a 3D
model hidden with KiCad 10's `(hide yes)`. 16 models in KiCad 10.0.5's own
library are written that way, and the refresh used to refuse those footprints.
Both tools now refuse a model whose `(opacity …)` is present but not a number,
where it used to be read as fully opaque. An absent opacity still defaults to
fully opaque.

Library properties (Datasheet, Description and custom fields) and each field's
layer and visibility are not part of this change (#789).

## Unreleased: grid-snapped coordinates are written as KiCad writes them (patch release)

A point snapped to the 1.27 mm grid is now rounded to the six decimals KiCad
writes. `bulk_move_schematic_components` used to write a symbol at
132 × 1.27 as `(at … 167.64000000000001 …)` and report the same value as
`placements[].new_y`. It now writes and reports `167.64`, and `add_wire`'s
`added_wire` echo is rounded the same way. The values differ by less than
1e-12 mm; nothing else in the request or response changes (#744).

## Unreleased: `open_schematic_viewer` reports a viewer that exits during startup (patch release)

`open_schematic_viewer` used to return `launched: true` as soon as the viewer
process spawned, even when it crashed straight away, for example on Linux with
no `DISPLAY` or `WAYLAND_DISPLAY`. It now watches the viewer for one second. If
the viewer exits in that time, the call is an error whose message gives the exit
status and the last 20 lines of the viewer's stderr, each cut to 500
characters. A viewer that is still running after that second gets the same
successful response as before. Every successful call now takes about one second
longer, and on the stdio transport no other request is answered during it.

The viewer no longer inherits the server's stdin and stdout, which carry the
stdio transport's JSON-RPC stream. Its stderr is read by the server and written
to the server log as `schematic_viewer` warnings, so that output now stops when
the server exits (#702).

## Unreleased: `get_board_extents` reads the live board and measures every item (minor release)

`get_board_extents` used to ask KiCad for the box of an empty item list.
KiCad 10.0.5 answers that with no boxes on every board, so the IPC branch never
answered. The tool then discarded the failure and answered from the saved file,
using only top-level `gr_line` endpoints and footprint anchor points (#688).

It now lists each class of board item and has KiCad measure every one in
`BBM_ITEM_ONLY` mode, which leaves footprint text out. It reads through the same
board-source contract as `get_layer_list`:

- **New argument:** an optional `board_source` (`auto`, `live`, `saved`). The
  default, `auto`, answers from KiCad when it holds the board.
- **When KiCad holds the board but cannot complete the read,** the call is
  refused rather than answered from a file that may be older than the editor.
- **The saved file is measured the way KiCad measures a live board:** pads,
  graphics with stroke width, tracks and arcs with width, vias and zone outlines.
  It agrees with KiCad item by item on its demo boards.
- **What the file cannot be measured for, it names:** board text, dimensions,
  text boxes, targets and the like are counted in `unmeasured_item_counts`.

Response changes:

- **New fields:**
  - `item_count`;
  - `measured_item_counts` and `unmeasured_item_counts`, objects keyed by item class;
  - `skipped_item_count` (unreadable items in the saved file);
  - `shared_kiid_count` (items KiCad listed under a KIID it had already listed);
  - `sources` (`{"bounds": "ipc"}` or `{"bounds": "saved_board"}`);
  - `source_evidence`.
- **`source`** still reads `ipc` or `file`.
- **A board with no items** now returns `null` for `x_min`, `y_min`, `x_max`,
  `y_max`, `width` and `height`, with `item_count: 0`. It used to return a zero
  box with `source: "empty"`.
- **Values change:** a saved-file answer now includes pads, tracks, vias, zones
  and stroke widths, so it is usually larger than before; a live answer is
  KiCad's own measurement.

`update_pcb_from_schematic` measures the live board the same way, and stages new
footprints 5 mm to the right of it. It used to stage them beside the page origin
(0, 0), because it read KiCad's empty answer as an empty board. Staged positions,
and therefore `plan_revision`, differ from plans computed before this change.
Apply already requires a fresh dry run.

`update_pcb_from_schematic` stages the footprints it adds beside the same live
measurement, and now says what that measurement covered. Its dry-run and apply
responses gain `staging`:

- `basis` is one of:
  - `complete_geometry`: every class was listed and measured;
  - `partial_geometry`: staged beside what KiCad measured, without the classes
    listed below (on KiCad 10.0.5, every board's tables and generators);
  - `empty_board`: every class was listed and none held an item;
  - `no_measured_geometry`: nothing was measured, but some classes could not
    be listed, so the board is not known to be empty. Staging starts at the
    origin.
- `unavailable_item_classes` uses the same shape as `get_board_extents`.

`staging` is `null` when the sync was refused before it read the board. It
never refuses a sync: staging is a starting position.

## Unreleased: `check_freerouting` reports where it searched (minor release)

The `jar_path` argument of `check_freerouting` and `route_specctra_dsn` was
described as "uses config default", but no Freerouting setting exists. Both
descriptions now list where discovery looks, in order: the directories named
by `KICAD10_3RD_PARTY`, `KICAD9_3RD_PARTY` and `KICAD8_3RD_PARTY`; the KiCad
10.0, 9.0 and 8.0 plugin folders `$HOME/Documents/KiCad/<version>/3rdparty/plugins`,
`$HOME/.local/share/kicad/<version>/3rdparty/plugins` and, on Windows,
`$USERPROFILE/Documents/KiCad/<version>/3rdparty/plugins`; `freerouting.jar` in
the server's working directory; `/usr/local/lib/freerouting` and
`/opt/freerouting`; then every directory on `PATH`. The search and both
descriptions are built from the same table of places, and the search itself is
unchanged.

When nothing is found, `check_freerouting` adds `searched_locations`: one
entry per location visited, with `kind`, `location_path`, `max_depth` and
`exists`, read from the server's own environment. `location_path` is always
absolute: a relative value from the environment is reported against the
server's working directory, where the search reads it. A location reached twice, such as the
`Documents` plugin folders when `HOME` and `USERPROFILE` are the same
directory, is searched once. When `jar_path` is passed and is not a file, it
reports `checked_path` and says so instead of giving download advice.
`route_specctra_dsn` now refuses such a `jar_path` with `file_not_found` naming
the path, where it used to answer "install Freerouting or pass jar_path"
(#787).

## Unreleased: `suggest_jlcpcb_alternatives` matches KiCad footprints and ranks by library type (minor release)

`suggest_jlcpcb_alternatives` used the last `_` segment of the footprint ID as
the package, so every standard KiCad footprint (`C_0402_1005Metric` becomes
`1005Metric`) matched nothing and returned `[]`. It now maps the footprint to
the package names LCSC uses: two-terminal chip parts to their imperial size
(`0402`), named discrete packages through a measured alias table (`SOT-23`,
`SOT-223`, `SOD-123`, `SMA` and others), and SOIC, SOP, TSSOP, MSOP, SSOP,
quad flat and leadless ICs by pin count and body size. Packages are compared
exactly, so `0402` no longer also matches `0402x4` arrays. A value without a
library prefix is still taken as LCSC's own package name, so `footprint: "0402"`
keeps working. A library footprint with no known LCSC package is refused with
`invalid_argument` on `footprint`, where it used to return an empty list.

The value now matches as a whole value in the description or the
manufacturer part number: no digit or `.` may come directly before or after
it. `10k` used to match `110kΩ` and `510kΩ`, and `20pF` matched `220pF`. Unit
spellings are not converted; `100nF` does not find `0.1uF`. An empty value is
refused.

Results used to be ordered by price alone. Parts with fewer than `min_stock_count`
units in stock (new, default 100) are now excluded. The rest are ranked Basic,
then Preferred, then Extended when `prefer_basic` (new, default true) is on,
then known price before unknown, price ascending, stock descending and LCSC
number. A stored price of 0 is treated as unknown (#582): it sorts after every
known price, and `max_price_usd` excludes it. The response adds
`package_match` (the rule and the LCSC names searched), `value_match`,
`ranking` (the criteria and the effective settings), `count`, `matched_count`
and `exclusions`, which counts the parts the stock floor and the price limit
removed (#785).

## Unreleased: `konnect init` refreshes stale Claude hook matchers (patch release)

A hook's `matcher` is built from the tool registry, so it changes when a board
tool is added, renamed or reclassified. `konnect init` used to skip any hook
whose command was already in `~/.claude/settings.json`, leaving an older
install matching the old tool set. It now rewrites the matcher of an entry that
holds only Konnect's handler. When a user handler shares that entry, Konnect's
handler moves to a new entry with the current matcher, and the user's handler
keeps its own. An install whose matcher is already current is not rewritten.
Extra copies of Konnect's handler, such as a hand edit can leave, are removed
so that each hook runs once.
The `Hooks: N entries patched` count now includes refreshed entries and a
removed legacy handler, so it is non-zero whenever the hook settings changed
(#739).

## Unreleased: `create_schematic` and `set_schematic_page` move to `sch_hierarchy` (minor release)

`create_schematic` and `set_schematic_page` move from the `sch_components`
toolset to `sch_hierarchy`. Both act on a whole sheet file rather than on a
symbol: one creates the file, the other sets its paper size and orientation.
Their names, arguments and responses are unchanged.

A client that loads only `sch_components` and then calls either tool now gets
`toolset_not_loaded` naming `sch_hierarchy`; load that toolset as well. With
`auto_load_toolsets` enabled the call loads it automatically, as before.

`sch_components` drops to 18 tools and `sch_hierarchy` rises to 14. The two
freed slots leave room under the 20-tool toolset cap for a symbol-mirroring
tool (#450).

## Unreleased: autonomous placement apply retired and decoupling evidence narrowed (#754)

`auto_place_from_schematic` is now a deprecated diagnostic planner only. Its
default dry-run still returns the deterministic proposed layout and placement
scores, with `applied: false`, `plan_status: "blocked"`, and a reason explaining
that autonomous whole-board mutation is retired. Passing `dry_run: false`
returns structured `plan_blocked` before any board write. Callers should make
small, explicit `move_component` operations, read the requested board back
after each batch, and run placement scoring and DRC before continuing.

`score_placement` no longer treats a shared ground rail as proof that a
capacitor decouples the nearest IC. A decoupling-distance deduction now requires
the capacitor and IC to share a non-ground net used by no more than eight
distinct references. The response adds `decoupling_associations`, which names
the qualifying net and its fanout, and `unproven_decoupling_caps`, which explains
why no conservative association was made. The existing `uncoupled_caps` field
is retained for compatibility. Scores can therefore increase on boards whose
previous apparent cap-to-IC pairing was supported only by a board-wide rail.

The deprecated `refine_placement_force_directed` planner continues to block
non-improving plans, including score ties. Use explicit moves when a
score-neutral change is justified by design intent rather than weakening this
safety gate.

## Unreleased: bounded schematic-transfer create groups (#658, terminal increment)

`update_pcb_from_schematic` now sends creates in ordered groups of at most 32
footprints. All groups and updates remain inside one recovery-enabled KiCad
commit: successful publication produces one Undo entry. Applied counts are
reported only after the whole transaction publishes. The first rejected,
malformed or late response stops the apply; there is no automatic group retry
or partial publication. Known failures drop the transaction; bounded late-reply
recovery and unknown-outcome reporting remain as described below.

This is an item-count bound, not a request-byte bound or a guarantee against
KiCad listener limits/timeouts. There is no new input, general timeout setting,
automatic publish-on-readback, or change to other creation tools.

Live acceptance on KiCad 10.0.6 / Windows created 70 real-footprint instances
in 32/32/6 groups, observed all references, and verified one native Undo restored
the entire pre-apply serialized board. Redo restored the entire published state;
a final Undo left the disposable board unchanged. The ignored regression is
`sync_chunk_live_one_undo_restores_entire_board`; run it only with a disposable
sole open board identified by `KONNECT_LIVE_CHUNK_BOARD`. Its native action names
are version-specific test probes, not a new production API.

## Unreleased: unknown IPC outcomes (#658, first increment)

A delivered IPC request whose receive fails, whose envelope cannot be decoded,
or whose status is missing is no longer reported as a KiCad rejection. A failed
transaction rollback also makes the outcome unknown and preserves the original
error. Shared live-board reads/writes return an error with
`error.kind: ipc_outcome_unknown`, `error.board_state: unknown`,
`error.retry_safe: false`, and `error.reason`. `update_pcb_from_schematic`
preserves this error instead of converting it to a preflight `conflict`.

Do not retry a mutation or edit the saved file on this result. Inspect and
reconcile the requested live board first: some or all of the mutation may have
been applied. Konnect does not send a blind transaction drop after an uncertain
operation or publish. The diagnostic includes the known commit identifier, but
does not claim a successful rollback. Known API refusals retain their existing
classification and ordinary failed batches still attempt a drop.

The second increment opts only `update_pcb_from_schematic` into bounded
late-reply recovery. It captures the serialized live target before beginning
the transaction. One receive remains alive for the ordinary 30-second window
plus a 30-second recovery allowance; NNG cancels the request if the receive
itself times out, so Konnect does not cancel at the ordinary boundary or resend
the request. A reply arriving after the ordinary window aborts the apply.
The remaining recovery allowance is shared by exact-target checks, dropping
the known commit, and observing a fresh serialized snapshot. Confirmed drop
plus a byte-identical snapshot of the same document returns an **error**, not
success: `error.kind: ipc_batch_recovered`, `board_state: unchanged`,
`drop_confirmed: true`, `retry_safe: false`, and `reason`.

No reply, malformed envelope, failed drop, changed target, unequal snapshot,
or exhausted recovery budget remains `ipc_outcome_unknown`. A late publish
reply never triggers an automatic drop. Request-timer resends are disabled
on this scoped client; NNG peer-disconnect retransmission is not an exactly-once
guarantee. Neither outcome authorizes automatic retry or saved-file fallback.
Other tools keep their existing timeout. No new tool or timeout setting is
introduced. Chunking and its live one-step-undo evidence remain tracked in
#658, which this partial increment does not close.

## Unreleased: sheet-pin geometry findings

`validate_sheet_pins` keeps its read-only `issue_count` / `issues` response,
and now counts stored sheet pins whose position disagrees with their
rotation-selected edge or lies past its corner. New geometry entries have
`kind: pin_position_mismatch` (or `invalid_pin_rotation` when no edge is
identified), `schematic`, `sheet`, `file`, `pin`, `stored_position`,
`expected_edge`, `error`, and `recovery`. An expected edge names its side,
fixed axis/coordinate and the other axis's finite span. An invalid rotation
has no expected edge. Existing label-name and missing-child findings remain.

Inspect these findings before loading/resaving in KiCad: KiCad may relocate
an inconsistent pin onto another pin and join their nets without an ERC
warning. Correct the intended side/position explicitly with `edit_sheet_pin`
and verify the netlist. The validator does not modify either schematic, and
the existing add/edit behavior when `side` is omitted is unchanged (#687).
## Unreleased: reading the board's physical stackup (minor release)

The `pcb_board` toolset adds `get_board_stackup`. It reads the physical
stackup of the board KiCad holds open through `GetBoardStackup`: each layer's
type, thickness and material, dielectric εr and loss tangent, the copper
finish, impedance control, edge settings, and the board thickness KiCad
computes from the stack.

`findings` lists fabrication values the board leaves unspecified and, when the
optional `expected` stackup is given, every value that differs from it. The
tool is read-only and requires the requested board to be open in KiCad; it
never reads the board file in its place. KiCad 10 declares
`UpdateBoardStackup` but does not implement it, so changes are made in Board
Setup (#716). This is an additive tool and response surface planned for the
next minor release.

## Unreleased: installed guidance drift is reported (minor release)

`get_installation_info` adds a `guidance` object (#728). From the standalone
binary it holds `probe_status: "ok"`, `bundle_version`, and one entry each for
`claude` and `codex`: a `state` (`not_installed`, `current`, `out_of_sync`),
the install `marker` (`path`, `version`, `legacy`) or `null`, and per-item
`files` and `hooks` whose `status` is `current`, `different`, `missing`, or
`unreadable`. A `different` hook adds a `reason`: `legacy_handler` or
`other_executable`. `marker.version` is `null` when the marker is not a plain
version string. A client with no marker and no installed file is
`not_installed` even if hooks remain, since `uninstall` removes only the hooks
of the binary that runs it. An embedded or library server reports
`probe_status: "not_available"`.

The server checks each client once per installed guidance version, identified
by the install marker alone. A new binary over the same marker does not
rescan. The first start for a marker scans and records the
state in `~/.konnect/.guidance-checked-claude` or `.guidance-checked-codex`.
`konnect init` and `konnect uninstall` delete that client's record, so a
re-init with the same version is checked again.
Each client entry carries `checked`: `now` when this process scanned, or
`earlier` when it reuses the record. An `earlier` entry has `state` and
`marker` but no `files` or `hooks`.

The `initialize` result's `instructions` gains a notice on the first
`initialize` after a scan that found a client `out_of_sync`. It holds one line
per such client, naming the marker version and the `konnect init` command to
run. Later starts with the same install marker omit the notice.

`konnect status` prints `[current]`, `[different]`, `[missing]`, or
`[unreadable]` for each skill file, agent, and hook in place of `[+]`/`[-]`,
and a closing `Guidance:` state line.

Nothing is installed or rewritten; the only files written are the two
records. A differing file is not classified as stale
or user-modified, because the version-only marker cannot tell them apart.

## Unreleased: opt-in custom fields in `batch_edit_schematic_components` (minor release)

`batch_edit_schematic_components` adds an optional `create_missing` boolean,
defaulting to `false`. Existing calls remain update-only. When it is `true`, a
missing custom field from an edit's `fields` object is created on every placed
unit of that component; a field already present on some units is updated there
and created on the remaining units in the same atomic file write.

Built-in properties remain update-only, and `Reference` cannot be routed
through `fields`. Custom field values must be strings. Duplicate assignments to
the same component and field are skipped after the first and reported in
`errors`, preserving the tool's existing partial-batch response contract.

Each successful field result adds `updated_units` and `created_units`; each
component result adds `updated_fields` and `created_fields`; the top-level
response adds `updated_unit_copies` and `created_unit_copies`. The existing
`updated_count`, `updated`, and `errors` fields keep their meanings.

## Unreleased: placed-footprint 3D-model editing (minor release)

The `pcb_components` toolset adds `set_placed_footprint_models`. It can inspect
the ordered 3D-model entries on one exact placed footprint, then append,
replace, or remove one zero-based entry. Every mutation requires the exact
`models_revision` returned by a current inspection and updates the complete
parent footprint through live KiCad IPC in one undo step.

Each model carries its path, offset, rotation, scale, visibility, and opacity.
Success is derived from a fresh readback; a changed precondition is refused as
`stale_target`, and an unconfirmed post-mutation state is reported as
`mutation_outcome_uncertain`. The tool requires the requested board to be open
in KiCad and never rewrites the board file behind the editor. This is an
additive tool and response surface planned for the next minor release.

## Unreleased: `route_pad_to_pad` reads its pads from the live board (patch release)

`route_pad_to_pad` wrote its tracks to the board open in KiCad but read the two
pad positions from the saved `.kicad_pcb`. After any unsaved move, including
one made by `move_component`, the track ended where the pad had been and the
call still reported `routed: true` (#700).

Both pads are now read from the board open in KiCad, the same lookup
`get_component_pads` makes first. The response adds `source: "ipc"`, and
`from` / `to` carry the live coordinates the tracks were drawn between. The two
segments of an L-bend are sent in one `CreateItems` rather than two. Arguments
are unchanged.

A footprint that is in the saved file but not on the live board is refused
with `Footprint 'X' not found on the board open in KiCad`, and a missing pad
with `Pad 'N' not found on 'X'`. Both are tool errors, and no track is written.
Before, the first case routed to the saved position, and a pad missing from
the file failed as an unclassified error rather than a tool result.

## Unreleased: `side` on the sheet-pin tools (minor release)

`add_sheet_pin`, `edit_sheet_pin`, and `import_sheet_pins` take one optional
`side`: `right`, `left`, `top`, or `bottom`, written as the KiCad rotations
`0`, `180`, `90`, and `270`. KiCad reads a sheet pin's edge from that rotation,
so `top` and `bottom` were unreachable: `add_sheet_pin` and `edit_sheet_pin`
had no rotation input at all and always wrote `0`, and `import_sheet_pins.side`
accepted only `right` and `left`.

Omitting `side` keeps the existing behavior exactly — the pin is written at
rotation `0`, on the right edge, and its position is not checked. **No existing
call changes meaning**, and nothing a caller could do before is refused now.

Supplying `side` also selects validation. The position is checked against the
named edge on both axes — the coordinate the edge pins the pin to, and the span
it runs along, corners inclusive — and a point that is not on it is refused with
`invalid_argument` naming the offending axis, before anything is written. Such a
point was previously written and then relocated by KiCad on load, so a caller
that starts passing `side` can see a refusal where it used to see a success
whose file did not describe the pin the editor showed. Surfacing that is what
the argument is for; omit `side` to keep the old behavior.

`import_sheet_pins` stacks a `top` or `bottom` import along the edge in x, as a
`right` or `left` import stacks down it in y, and continues after the pin that
reaches furthest along the edge it was given rather than after every pin on the
sheet or after a count of them — an edge holding pins in slots 1 and 3 is filled
through slot 3, so the import takes slot 4 and the gap at slot 2 is left alone.

**This can refuse an import that previously succeeded.** A single pin sitting on
an edge's last slot fills it through that slot while every slot before it stays
empty; the import continues after the furthest pin rather than filling the gap,
so it now returns an error where it used to place pins into the free space. The
refusal says how many slots below the outlying pin are empty and names moving or
deleting that pin as the remedy, rather than sending the caller to `edit_sheet`.
An imported pin is never written onto a coordinate something already stands on.
The stack still continues after the furthest pin genuinely on the edge rather
than filling gaps below it, but any slot already occupied is stepped over — by a
pin the rotation cannot attribute to an edge, by one `edit_sheet` stranded past
the end when it shrank the sheet, and by the corner KiCad would clamp such a pin
back onto. A count of those pins is not enough: it says how many to step past,
not where they are, so an import of several labels used to walk onto them.

Edge capacity is measured with the same slack the slot arithmetic uses. A span
that is an exact number of slots long does not divide to an exact integer once
it has been through a subtraction, so an edge could be judged one slot shorter
than it is — which decided whether a pin counted as being on the edge at all,
and so whether an import could overwrite it. It
derives every position itself, so it validates every one of them against that
edge before it writes any: an import that would run past a corner is refused
entire, with nothing written, rather than letting KiCad clamp the overflow onto
the corner. A sheet whose labels no longer fit on one edge therefore returns an
error where it previously returned success over a silently relocated pin.

Response `x`, `y`, and `side` are derived from the sheet pin read back out of
the committed file rather than echoed from the request; `import_sheet_pins`
reads `side` off a pin it actually saved and reports `null` when it saved none.

`edit_sheet_pin` gains `changed` and `requested_fields` next to the existing
`changed_fields`, matching `edit_sheet`. `changed_fields` now carries `side`
only when the rotation actually differs, so restating the edge a pin is already
on is reported as the no-op it is and commits nothing. The other fields keep the
behavior they had. Existing response fields keep their names and their meanings.

No tool, argument, or existing response field was renamed or removed. This
additive schema and response change is planned for the next minor release.

## Unreleased: `batch_connect_to_net` takes `connect_to_net`'s placement options (minor release)

`batch_connect_to_net` could only put a local label on each pin endpoint.
`connect_to_net` draws a wire stub, lets the caller choose its direction and
can place a global label, so a sheet built with the batch tool looked
different from one built pin by pin (#701).

The batch tool now takes `stub_length`, `direction` and `label_type`. Each one
applies to every pin in the call, and an explicit value places exactly what
`connect_to_net` places with the same value. The defaults keep the old output:
`stub_length: 0` (label on the endpoint, no wire), `direction: "auto"` and
`label_type: "net_label"`. `stub_length` must be `0` or more. Unlike
`connect_to_net`, `0` draws no wire at all rather than a zero-length one.

Each pin gets its own stub wire. Where a label of the net already sits at a
stub's end, from the file or from an earlier pin in the call, the batch reuses
that label instead of stacking a second one. An entry is `deduplicated` only
when the pin's wire and label both already exist.

`net` is accepted as an alias of `net_name`. Giving both with different values
is refused with `invalid_argument` on `net`, and nothing is written. Giving
neither is `invalid_argument` on `net_name`, as before.

A call that uses the defaults gets the same response as before. When any
option differs from its default, each `added` entry also reports `direction`,
`label` (`x`, `y`, `rotation`) and, for a drawn stub, `wire`. The top level
then also reports `stub_length` and `label_type`.

## Unreleased: `reload_server` and `get_installation_info` follow a replaced binary on Linux (patch release)

On Linux, once an update replaced the file at the serving binary's path,
`/proc/self/exe` gained a ` (deleted)` suffix. Both tools used that path
literally: `reload_server` failed with "could not open the Konnect binary at
… (deleted)", and `get_installation_info` reported
`binary_on_disk.probe_status: "launch_failed"` (#699).

When that suffixed path does not exist, both now use it without the suffix,
which is the installed path holding the update. `reload_server` probes and
loads that file under its existing version checks. `get_installation_info`
reports it as `runtime.executable_path` and probes it for `binary_on_disk`, so
`newer_than_running` reflects the pending update. Other platforms, and a
Linux binary that was not replaced, are unaffected.

## Unreleased: an omitted reference keeps the library prefix (patch release)

`add_schematic_component` and `batch_place_components` wrote a bare `?` when
the caller passed no `reference`, dropping the library symbol's prefix.
`annotate_schematic` then numbered the symbol `1`, and a `#`-prefixed symbol
such as `power:PWR_FLAG` lost the `#` that keeps it off the board (#669).

The default is now the library `Reference` property plus `?` (`R?`, `#FLG?`),
as eeschema places a symbol, so annotation yields `R1` and `#FLG01`. It
appears in the written symbol, its `(instances …)` records and the response's
`fields.Reference`. A library symbol with no `Reference` property still gets
`?`. An explicit `reference` is unchanged, and so is `batch_place_components`'
failure entry, which still reports `"reference": "?"` for an entry that named
none.

## Unreleased: `run_erc` reports coordinates that can be found on the sheet (minor release)

KiCad's ERC **JSON** writer divided every violation coordinate by 100, from
the release that introduced it (8.0) through 10.0.6: it formatted schematic
internal units through `pcbIUScale` (1e6 IU/mm) where the text report used
`schIUScale` (1e4 IU/mm). `run_erc` reads that JSON, so a pin
`get_schematic_pin_locations` puts at `(100.33, 104.14)` came back from
`run_erc` at `(1.0033, 1.0414)` — a location that cannot be found on the sheet
(#541). Upstream fixed it in `6d8e1fe` for KiCad 10.0.7
([kicad#25582](https://gitlab.com/kicad/code/kicad/-/issues/25582)).

`run_erc` now checks the `kicad_version` the report states — the binary that
wrote those numbers — and says what it did in a new `coordinates` object:

- `status: "corrected"` — an affected version wrote the report; every `x`/`y`
  was multiplied by 100, and `scale_applied` says so. This is the change a
  caller sees: coordinates from KiCad 10.0.6 and earlier are now 100× larger,
  and match `get_schematic_pin_locations` for the same pin.
- `status: "verbatim"` — KiCad 10.0.7 or newer wrote it; coordinates are
  KiCad's own, untouched.
- `status: "withheld"` — the version could not be placed on either side of the
  fix (no `kicad_version`, an unrecognized one, or a development build, whose
  version cannot date it against the fix). No `x`/`y` is reported at all;
  KiCad's raw numbers ride along as `kicad_reported_x`/`kicad_reported_y` on
  the violation and on each item, deliberately under a name that is not a
  location. `coordinates.reason` says why.

`run_erc`'s optional `output` file changes with it: it used to hold the
filtered violation array alone, and now holds the whole response — the same
JSON the tool returns, with `violations` under that key beside `coordinates`.
That file is the copy handed to another tool or another person, so it must not
carry a coordinate without the block saying what the coordinate is worth. A
consumer of that file reads `<file>.violations` where it used to read the
top-level array.

One case the boundary cannot see: a KiCad built from the 10.0 branch between
the 10.0.6 release and the 10.0.7 one carries the fix but still stamps its
reports `10.0.6`, because `kicad_version` comes from `KICAD_SEMANTIC_VERSION`,
which upstream leaves at the last released version until the release commit
bumps it. Such a build reports correct coordinates and `run_erc` will multiply
them by 100. Nothing in the report distinguishes it from the affected release.
Released KiCad builds are unaffected, and only released builds are the
supported contract: an in-between branch build is outside it (maintainer
decision on #541). If you run a self-built 10.0-branch KiCad, check `coordinates.kicad_version` against your own build and treat a
`"corrected"` status from it as the one case where the correction is wrong.

`pcb drc` has its own report writer and never carried the defect, so
`run_drc`, `get_drc_violations` and every DRC coordinate are unchanged.

A caller that compensated for the scaling itself must stop: read
`coordinates.status` instead, and multiply only when something else says to. A
caller that reads `x`/`y` unconditionally must handle their absence when
`status` is `withheld` — where it previously received a number that could be
off by 100× with nothing saying so. KiCad scales the lengths quoted inside its
own violation *text* the same way ("Horizontal Wire, length 0.1270 mm" for a
12.70 mm wire); Konnect does not rewrite KiCad's prose, and
`coordinates.reason` states that.

## Unreleased: `run_erc` refuses a report it does not recognise (patch release)

`run_erc` decoded kicad-cli's JSON report leniently: a missing or wrong-typed
`sheets` array produced an empty violation list, and a sheet without a
`violations` array was skipped. Zero violations is what a clean schematic looks
like, so a report Konnect did not recognise — the configured `kicad_cli` not
being KiCad's, a wrapper script, a truncated file, a future schema — was served
as `total: 0, errors: 0, warnings: 0` (#581). `run_drc` already refused the
equivalent DRC case.

`run_erc` now returns an error that says what was wrong: no `sheets` array
(naming the top-level keys it found), an empty `sheets` array, or a sheet with
no `violations` array (naming the sheet). kicad-cli writes all three for every
schematic; a blank sheet still reports its root with `"violations": []`
(measured on 10.0.5), so a real ERC run is unaffected. Fields the schema leaves
optional (`items`, `pos`, `uuid`) stay optional. No argument or success-path
response field changed.

## Unreleased: placement stops trusting the outline's bounding box (minor release)

`score_placement`, `auto_place_from_schematic` and
`refine_placement_force_directed` treated every Edge.Cuts outline as its
bounding box (#594). On a concave, notched, rounded, rotated or
multi-boundary board, a part could sit inside the bounding box but off the
board and still score as inside it, or be placed there.

Konnect now classifies the outline. It is `rectangular` only when it is
provably an axis-aligned rectangle: a single `gr_rect`, a four-vertex
`gr_poly` whose edges are the rectangle's four sides in order, or four
`gr_line` segments that are its four sides, each once. Any other outline
that parses is `unproven`, and there is no containment engine for those
shapes: the bounding box is reported as advice, never as proof.

- **`score_placement`** adds `outline_shape` (`"rectangular"`, `"unproven"`
  or `"missing"`) and `outline_unproven: bool`. On an unproven outline the
  `outside_outline` hard failure and the connector-edge check are skipped,
  and the verdict is the new `outline_unproven` instead of `pass`. Verdict
  precedence is `hard_fail`, then `outline_missing`, then
  `outline_unproven`, then `pass`. A rectangular outline scores exactly as
  before.
- **`auto_place_from_schematic`** and **`refine_placement_force_directed`**
  refuse an unproven outline with `error.kind: "plan_blocked"`, naming the
  operation and the advisory bounding box, whether `dry_run` or apply was
  asked for. Nothing is planned or written. A rectangular or missing
  outline behaves as before.
- **`place_decoupling_caps`** reports `outline_unproven` in its planned
  verdict and blocks application on an unproven outline. A dry-run can
  expose the blocked plan, but its advisory bounding box cannot authorize
  a write.

No argument changed. A caller that treated `score_placement`'s `pass` as the
only non-failing verdict must also handle `outline_unproven`. On such a
board, place parts with small explicit moves and check the saved board with
KiCad DRC.

## Unreleased: configuration tools refuse a file they cannot use (minor release)

`load_user_config`, `save_user_config`, `load_project_config`,
`save_project_config`, `get_effective_config`, `add_design_rule` and
`list_design_rules` treated a preferences file that failed to parse, or failed
to read for any reason, as if it did not exist. The load answered with
Konnect's defaults and said "User preferences loaded."; the next save then
wrote those defaults, plus the one key being set, over the user's file (#580).

A configuration file now has four states that are never merged:

- **absent** — the defaults, and the response says so: `source: "defaults"`
  (`"file"` otherwise). `load_user_config` still leaves the defaults on disk
  for the user to edit, and reports `persisted: true|false` with
  `persist_error` instead of discarding a failed write. `load_project_config`
  writes nothing, as before.
- **loaded** — unchanged.
- **malformed** (invalid JSON, or a root that is not an object) and
  **unreadable** (permissions, a directory at the path, invalid UTF-8) — a
  structured refusal, `error.kind: "invalid_configuration"`, carrying `path`
  and a `reason` starting `malformed_json:` or `unreadable:`. Nothing is
  written. Repair or move the file and retry.

The saves (`save_*_config`, `add_design_rule`) refuse in the same two states,
keep every other key, persist with an atomic conditional write against the
text that was read (an atomic no-clobber create when there was no file), and
answer from the file as read back. They add `path` and `created`. A
persistence error, including the conditional writer's `conflict`, is
`mutation_outcome_uncertain`: that writer reports a conflict both before a
replacement and after one whose readback differs, so the response does not
claim nothing was written — read the file before retrying. The one no-write
statement is a file that appears while Konnect is creating one, which is a
`conflict`. `get_effective_config` and `list_design_rules` add `sources:
{user, project}` (`"file"`, `"defaults"`, or `"not_configured"` when there is
no project directory) and refuse, naming which file, rather than merge
defaults in place of one that cannot be used.

No argument changed. A caller that relied on a broken preferences file being
silently reset must now repair or remove it.

## Unreleased: `get_schematic_component` and `list_schematic_components` return every property (minor release)

Both tools answered from a fixed list of keys, so neither reported a custom
property such as `LCSC` or `MPN` (#679).

Each now carries one `properties` object: every property on the placed symbol
by name, standard and custom alike. `get_schematic_component` reads it from the
lowest-numbered unit, the unit that already supplies `x`, `y` and `uuid`; each
`list_schematic_components` row reads its own unit. A name repeated on one
symbol reports its first value, the one `value` and `footprint` are read from.

No tool, argument, or existing response field was renamed or removed.

## Unreleased: `add_power_symbol` snaps to the schematic grid (patch release)

`add_schematic_component` and `batch_place_components` snap the requested
position to KiCad's 1.27 mm schematic grid; `add_power_symbol` wrote it as
given (#662). Wires and labels are snapped too, so a power symbol left off the
grid could not be reached by them: ERC reported the endpoint off grid and the
power pin unconnected.

`add_power_symbol` now snaps like the other two placers. No argument or
response field changed. `x` and `y` in the response were already read back
from the committed file, so they now report the snapped position. A request
that was on the grid, which includes any pin endpoint of a placed component,
lands exactly where it did before; only an off-grid request moves, by at most
0.635 mm on each axis.

## Unreleased: `update_pcb_from_schematic` names every footprint it cannot place (minor release)

One library footprint the typed placement path cannot carry (custom-shape pads
today) turned the whole dry run into a `conflict` with a single diagnostic that
named neither the footprint nor a part: `reference: null`, no footprint id, and
preparation stopped at the first failure, so a second unusable footprint stayed
hidden until the first was replaced. Separately, a connected pad the footprint
does not have was checked only during apply, so a dry run could say `ready` for a
plan whose apply then failed with `footprint J601 has no pad 3`.

Both are now found while planning, and named. Status is still `conflict` and
nothing is planned or applied.

- Every diagnostic gains `references`, the list of every part it concerns, and
  `footprint_id`, the library footprint it is about or `null`. `reference` keeps
  its meaning: the one part concerned, or `null` when there are several or none.
  For the existing single-part diagnostics `references` holds that one part.
  This includes the single `preflight_conflict` diagnostic of a refusal before
  any plan exists (saved hierarchy, netlist export, IPC preflight), which used
  to carry only `code` and `message` and now carries `reference: null`,
  `references: []` and `footprint_id: null` as well.
- There is one diagnostic per footprint that cannot be prepared, listing every
  part that needs it. Its `code` says which stage failed, in the vocabulary
  `update_footprints_from_library` already uses:
  `footprint_library_resolution_failed` (the library id does not resolve),
  `footprint_library_read_failed` (the file cannot be read) and
  `unsupported_library_footprint` (it holds something Konnect cannot place).
  **Changed value:** the custom-pad case was reported as
  `footprint_library_resolution_failed`, although the library resolved; it is
  now `unsupported_library_footprint`.
- New code `footprint_pad_missing`: the schematic connects a pad the library
  footprint (for an addition) or the live footprint (for an update) does not
  have. It carries `reference` and `footprint_id`, and the message names the pads.

Callers do not change their requests. A caller that matched
`footprint_library_resolution_failed` to detect custom-shape pads should match
`unsupported_library_footprint` instead. Custom-shape pads were still not
supported at this point; the fix was that the refusal said which footprint to
substitute and for which parts. (Later supported; see the entry above.)

## Unreleased: `get_layer_list` and `get_netclasses` answer about the live board (minor release)

Both tools previously parsed the saved `.kicad_pcb` unconditionally. A board
open in KiCad with unsaved changes was therefore answered from the file on
disk, and nothing in `get_layer_list`'s response said so.

Both now take an optional `board_source` selector:

- `auto` (the default, and what an existing caller gets) uses the exact board
  KiCad holds open, and reads the saved file only when the response can state
  why no live observation was used;
- `live` returns a structured error unless the exact board is open in a
  reachable KiCad;
- `saved` inspects the last saved file and reports that unsaved editor changes
  are excluded.

Under `auto` and `live`, a query that fails after KiCad has positively
identified the board — a rejection, or an editor this session had reached that
is no longer reachable — is returned as an error rather than answered from the
saved file.

Under `live`, a reachable KiCad that holds some other board returns the
established `wrong_document` error naming the boards it does hold, rather than
a generic unavailability.

A KiCad running with no PCB editor open — the project manager alone, which
refuses `GetOpenDocuments` itself — is not a live board and never identified
one, so `auto` answers from the saved file and reports
`no_pcb_editor_at_endpoint` (or its `…_with_editor_lock` /
`…_with_uninspectable_lock` forms). `live` refuses. A board this server
observed live before that editor closed is the exception and still refuses, as
`unsafe_file_fallback`. Mutating tools treat this state exactly as they did
before it had a name.

An endpoint whose build does not implement `GetOpenDocuments` at all falls back
the same way, under its own reason `open_documents_unimplemented_at_endpoint`
(with the same two lock forms). It is reported separately because it is not
evidence about KiCad's editors: nothing was identified, and a board may still
be open with unsaved changes behind a command that was never answered.

Both responses gain a `sources` object naming the origin of each domain
(`ipc`, `saved_board`, `project_file`, `derived`, `unavailable`) and a
`source_evidence` object carrying `board_state`,
`excludes_unsaved_editor_state`, a machine-readable `reason` and its prose
`detail`. `get_layer_list` additionally reports `copper_layer_count` and a
per-layer `display_name`; its `id`, `type` and `user_name` remain file-backed
and are `null` for a layer the live editor has enabled that the saved file does
not carry. `get_netclasses` keeps its existing `nets_source` string, whose
wording now also covers the live case.

`get_layer_list` also refuses, rather than answering, when KiCad returns an
`AS_OK` with no enabled-layer set: no board has zero enabled layers, and
reporting that non-answer as a live stackup of nothing would be a confident
lie about a board whose real stackup is in the file. A layer whose *name*
KiCad declines is different — the enabled set it did give still stands, and
that layer reports its canonical name.

The `display_name` lookups are one IPC round trip per layer, and together they
get ten seconds of KiCad's time. That is a bound on the waiting, not only on
when the last lookup may start: the lookups stop once it is spent, and each one
that starts waits at most what is left of it rather than the client's usual
30-second reply timeout. A live read of a KiCad that slows to a crawl therefore
returns inside the bound, with `display_name: null` on the layers it did not
get to and the canonical `name` on every layer as always.

`error.kind: "unsafe_file_fallback"` can now be returned by a read. It carries
the same `reason` as the write path — the fact is the same one — but nothing
was going to be written: reporting the saved file as current is the unsafe act
it refuses. `board_source: "saved"` inspects that snapshot deliberately.

Callers that want the previous behaviour exactly should pass
`board_source: "saved"`.

## Unreleased: `add_power_symbol` spells designators as eeschema does (patch release)

`add_power_symbol` numbered its hidden designators `#PWR001`, `#PWR002`, and
past ninety-nine `#PWR100`. eeschema writes the prefix, a `0`, then the number:
`#PWR01`, `#PWR010`, `#PWR0100`. `annotate_schematic` already follows eeschema,
so one sheet could carry both spellings of the same series.

`add_power_symbol` now uses the same rule. The `reference` it reports, and
writes to the `Reference` property and to each instance record, changes for
numbers 1 to 9 (`#PWR001` becomes `#PWR01`) and from 100 upward (`#PWR100`
becomes `#PWR0100`). For 10 to 99 the two spellings are the same text. No field
is added, removed or renamed.

Designators already in a file are not rewritten. The older spellings still
count toward the free-number search, so a sheet holding `#PWR001` and `#PWR002`
is handed `#PWR03`, never a duplicate. A caller that matched the literal text
`#PWR001` should read `reference` from the response instead.

## Unreleased: force-directed refinement refuses unsafe plans

`refine_placement_force_directed` is deprecated as a recommended bulk-cleanup
workflow. Its global-net spring model can pull one footprint toward every
other footprint sharing a board-wide rail, and a non-converged plan previously
applied without proving that it improved placement.

Dry-run responses now include `plan_status`, `blocking_reasons`, and
`displacement_mm` for each planned move. A plan is blocked when it does not
converge, does not improve the shared placement score, retains a hard-fail
verdict, places a courtyard outside the board outline, exceeds the optional
positive `max_displacement_mm`, or omits that limit. Dry-run still returns a
blocked plan for diagnosis. Apply mode returns structured `plan_blocked` before
the first mutation, and therefore requires `max_displacement_mm` even though
the argument remains optional for diagnostic dry-runs.

Use bounded explicit `move_component` / `rotate_component` operations derived
from schematic function, with `score_placement` and KiCad DRC after each small
batch, instead of treating the deprecated heuristic as an automatic placer.

## Unreleased: hierarchical sheets open without KiCad repair (patch release)

`add_hierarchical_sheet` and `duplicate_sheet` previously omitted canonical
KiCad 10 sheet defaults and the root schematic's page-one instance/footer
records. CLI ERC and PDF export still succeeded, but opening the generated root
in Eeschema displayed an automatic-repair warning and changed the file on save.

New and duplicated sheets now carry the defaults observed in a real KiCad
10.0.6 repaired-save, and a hierarchy root gains `sheet_instances` and
`embedded_fonts` only when those records are absent. Existing footer records
are preserved. Callers do not need to change their requests.

## Unreleased: `place_decoupling_caps` requires exact references

`place_decoupling_caps` no longer discovers capacitors by looking for any net
shared with the target IC. A board-wide net such as GND made that inference
select unrelated parts and could generate a row far outside the board.

Callers must now supply a non-empty `capacitor_references` array containing the
exact existing footprints to move. Those references are trusted as the
caller's design intent; Konnect does not apply a reference-prefix or value
heuristic to second-guess them. Missing, duplicate, unknown, or geometrically
unplaceable references return structured invalid input before planning.

Dry runs now report `plan_status` (`applicable` or `blocked`) and
`blocking_reasons`. A target outside the board outline, a non-improving score,
or a newly introduced hard failure blocks the plan. Apply mode evaluates the
same plan and returns a structured `plan_blocked` error with the same reasons
before writing. Existing net-inference callers must choose the exact references
from schematic evidence and pass them explicitly.

## Unreleased: component replacement preserves pin junction and no-connect intent

`replace_component` previously changed a placed symbol's library identity and
reported success without re-evaluating the junction dots at its old and new
pin endpoints. A replacement whose new pin landed on a wire could therefore
look connected while remaining absent from KiCad's netlist; a pin that left a
wire could strand an unjustified dot.

Replacement now reconciles the whole old/new pin-endpoint difference and
commits the symbol, carried no-connect markers, and junction changes in one
conditional atomic write. A no-connect marker follows a protected pin only
when the old pin maps to exactly one new pin with the same placed-symbol UUID,
unit, and pin number. Local geometry is intentionally allowed to change;
removed, renumbered, or duplicated protected pins return a structured refusal
before writing instead of guessing correspondence.

The response gains `junctions_added_count`, `junctions_pruned_count`,
`no_connects_moved_count`, and `no_connects_moved`. Existing component fields
are now bound to the selected UUIDs and read back from the committed file. An
unprovable committed result returns `mutation_outcome_uncertain` rather than
echoing the requested library identifier as proof.

## Unreleased: region moves preserve pin junction and no-connect intent

`move_region` previously translated every selected symbol unit and reported a
successful placement without re-evaluating the junction dots at any moved pin.
A pin moved onto the interior of a wire therefore looked connected in
eeschema but remained unconnected in KiCad's netlist; a pin moved away left an
unjustified dot behind. No-connect markers were also left at their old
coordinates.

Region movement now treats the selected units as one placement change. It
carries no-connect markers by stable pin identity, reconciles the whole-sheet
symmetric pin-endpoint difference once, and commits symbols, markers, and
junctions in one conditional atomic write. Whole-region reconciliation is
important when selected pins swap coordinates: processing the symbols one at
a time could briefly invent or remove a dot that remains justified by the
complete move.

The response gains `junctions_added_count`, `junctions_pruned_count`,
`no_connects_moved_count`, and `no_connects_moved`. Returned placements are
read back from the committed file. If a marker cannot be followed one-to-one,
the tool returns a structured `ambiguous_target` or `stale_target` error and
leaves the schematic byte-identical. If committed readback cannot prove the
selected UUIDs landed at their requested positions, the tool reports
`mutation_outcome_uncertain` rather than echoing its plan as success.

The tool still moves symbols only; it does not stretch or reroute connected
wires. Re-route the affected nets after a successful region move.

## Unreleased: batch placement preserves pin-on-wire connectivity

`batch_place_components` previously placed a pin directly on the interior of
an existing wire without adding the junction KiCad requires at that point. The
sheet looked connected, the tool reported a complete placement, but KiCad's
netlister left the pin unconnected. Single-component placement already handled
the same geometry correctly.

Batch placement now reconciles every new pin endpoint once after planning the
whole batch and commits the symbols and required junctions in one conditional
atomic write. Its response gains `junctions_added_count` and
`junctions_pruned_count`; existing fields keep their meanings. A batch that
does not change junction state reports zero for both fields.

## Unreleased: `set_active_layer` refuses instead of corrupting KiCad 10 boards

`set_active_layer` previously inserted an `(active_layer "...")` entry into the
board's `(setup ...)` block. KiCad 10.0.6 does not support that document token:
active layer is editor-session state, and a board containing the inserted entry
cannot be loaded.

The tool now returns a structured `unsupported_capability` error and leaves the
board byte-identical. There is no supported replacement call in the bundled
stable KiCad IPC protocol. If v0.12.0 already changed a board, close it, make a
backup, remove only the injected `(active_layer "...")` line, and reopen it.
See [Troubleshooting](TROUBLESHOOTING.md#a-board-no-longer-opens-after-set_active_layer).

## Unreleased: a stale-target refusal is bounded, not one line per symbol (patch release)

Every mutating schematic tool preflights placed-symbol instance metadata. When
that check refused, `error.reason` carried one `"{reference}: observed [...],
expected [...]"` line per stale symbol. A sheet goes stale as a whole — copy a
`.kicad_sch` to a new filename stem and every symbol records the old project
name — so the answer repeated one fact once per symbol: 18 535 B of `reason` and
a 37 301 B response for a 46-symbol sheet, growing linearly with the sheet (#592).

`reason` now names the expected instance identity once, states how many of the
sheet's placed symbols are stale, and groups the symbols by their diagnosis,
naming at most three symbols and five distinct diagnoses before counting the
rest. Instance lists themselves are never sampled — an elided path is one the
caller cannot write back:

```text
placed-symbol instance metadata disagrees with project 'demo': 46 of 46 placed
symbols are stale; every symbol must record exactly [demo:/<root>/<sheet>];
RV201, C201, R203 and 43 more (46 symbols): observed [old:/<root>/<sheet>]
```

The same sheet now answers in 1 373 B. Symbols that disagree with each other
keep separate entries, so a mixed sheet still names each distinct failure.

The guard itself is unchanged: the same documents are refused, `error.kind`
stays `stale_target`, `error.target` is unchanged, and nothing is written. Only
the `reason` text — and the `message` that interpolates it — is shorter. Callers
matching on `error.kind` need no change; a caller parsing individual symbols out
of `reason` should read the sampled identities and counts instead, or inspect
the file. `reason` remains prose for a human or a model, not a parsed field.
## Unreleased: a placement change carries the no-connect on the pin it moves (minor release)

A no-connect marker is a sheet item at a coordinate, so
`move_schematic_component`, `rotate_schematic_component` and
`bulk_move_schematic_components` used to leave it where it was while the pin it
protected moved away. The junction pass then saw
an unprotected pin, and where that pin had landed mid-span on a wire it wrote a
dot — putting the pin the caller had explicitly declared unconnected onto that
net (#626). ERC reported the stranded marker; nothing reported the new
connection.

All three now treat the marker as intent attached to a pin. The marker is
followed by symbol instance UUID, unit, pin number and library pin geometry —
never by coordinate coincidence alone — and moves in the same write as the
symbol, so the junction pass sees it at the arrival point and adds no dot.

All three responses gain `no_connects_moved_count` and `no_connects_moved`, an array
of `{ uuid, from: { x, y }, to: { x, y } }` read back from the written file.
A placement change that carries nothing reports `0` and `[]`. No existing field
changes meaning, and `junctions_added_count` on a move or bulk shift can now be
`0` where it was `1`, which is the fix.

`move_region` and `replace_component` now inherit this contract together with
their whole-mutation junction reconciliation as documented above (#623,
#625). `batch_place_components` reconciles its newly placed pins as documented
above (#622).

A placement change that cannot follow a marker one-to-one now **refuses before
writing** instead of orphaning it:

- `ambiguous_target` when the pins under one marker land on different points —
  two pins stacked on it with only one of them moving — or when carrying it
  would stack two markers on one point. `target` names the marker and its
  position; `candidates` name the competing pins or markers.
- `stale_target` when the sheet cannot answer for the marker at all: a
  `lib_symbols` lookup that failed, a placed symbol with no UUID, or a marker
  with no UUID to follow.

A refusal leaves the file byte-identical. The remedy depends on which one it is:

- For `ambiguous_target`, delete or replace the competing marker with
  `delete_no_connect` / `add_no_connect`, then repeat the placement change.
- For `stale_target` naming unresolved pin geometry, repair the sheet rather
  than the marker: the refusal is sheet-wide, so **one** placed symbol whose
  `lib_symbols` entry is missing blocks every placement change on a sheet that
  has any no-connect, including changes nowhere near a marker. An unresolvable
  symbol means Konnect cannot tell which pins sit under a marker at all, and
  `delete_schematic_component` already refuses the same way for the same
  reason. Re-embed the definition (re-place the symbol, or restore the
  `lib_symbols` entry) and retry.
- For `stale_target` naming a marker with no UUID, delete and re-add that
  marker so KiCad's writer gives it one.

## Unreleased: explicit live-board synchronization for CLI DRC

`run_drc` and `get_drc_violations` accept `sync_live_board: false` and
`refill_zones: false` by default. Existing calls continue to check the saved
file without requiring IPC. To check recent editor changes, finish other
mutations first and call either tool with `sync_live_board: true`. Konnect binds
the exact requested open board, optionally refills and waits for KiCad to stop
returning `AS_BUSY`, saves that same document, verifies its native snapshot
against the saved file, and only then runs CLI DRC. A changed source during DRC
invalidates the result rather than being reported as synchronized evidence.

Both summaries add `source: "saved_file"`, `live_board_synced`,
`zones_refilled`, and `zone_refill_source` (`"ipc"`, `"kicad_cli"`, or null).
These do not turn CLI DRC into an unsaved in-memory check. Without synchronization,
CLI zone refill is analysis-only and does not save the open editor's board.
Standalone `refill_zones` now binds its requested board, waits for completion,
returns a structured refusal on failure, and reports `saved: false` on success.

Wrong targets and unavailable IPC stop before mutation/CLI. Once refill/save
has been attempted, failed or unproven work returns `mutation_outcome_uncertain`
with the requested path and operation. Inspect/reconcile the editor and saved
file before retrying; Konnect does not replay a possibly applied mutation or
fall back to a different board. See [DRC synchronization](DRC_SYNCHRONIZATION.md).

## Unreleased: `rotate_schematic_component` reconciles junctions (minor release)

A turn relocates a symbol's pin endpoints exactly as a move does, but only
`move_schematic_component` re-judged the junction dots at the points its pins
left and arrived at. A pin turned off a wire left its dot behind with nothing
to justify it, and — the half that changes the design rather than the picture —
a pin turned *onto* a wire mid-span got no dot, so KiCad left it off the net it
visibly touches (#615).

`rotate_schematic_component` now makes the same reconciliation call, with the
same rules: a dot is pruned when nothing is left to justify it, and one is
added only where a pin has landed mid-span on exactly one wire with no
no-connect flag at the point.

The response gains the two keys the move has always carried, always present:

- `junctions_added_count`
- `junctions_pruned_count`

Both are derived from the reconciliation that actually ran, not predicted. No
argument changed and no existing response key changed in name, shape or
content. A caller that reads only the old keys is unaffected; one that assumed
a turn never touches junction dots will now see the dots it used to have to
repair by hand.

Sheets a previous version left behind are not migrated by this change. A
stranded dot costs no connectivity and can be deleted at leisure; a *missing*
dot does cost connectivity, and the repair is `add_junction` at the pin's
coordinate, or re-running the turn.

## Unreleased: fixed tool arguments reject unknown keys (patch release)

Following #551's validator, #546 closes fixed tool argument records before
advertising and compiling their schemas. Unknown top-level arguments and unknown
fields in fixed nested records now return `invalid_argument` before a handler
runs. For example, use `query` rather than `part_name` in `search_symbols`, and
`rotation` rather than `rotaton` in `create_footprint.pads`. A missing required
field still takes precedence over other validation errors. Correct the named
field using the current `tools/list` schema, then retry; a refusal writes nothing.

Intentional caller-keyed maps remain extensible: schematic custom `fields`,
field-name keys in `field_placements`, routing `net_map`, and template
`net_mappings`. Fixed placement records inside `field_placements` are closed.
Arbitrary configuration `value` data remains unrestricted. The optional footprint
model `offset`, `scale`, and `rotate` records now declare numeric `x`, `y`, `z`
fields; omission keeps the existing coordinate defaults.

Previously ignored extension keys on fixed records are no longer accepted.
Tool authors must explicitly declare `additionalProperties: true` or a value
schema for intentional caller-keyed maps. Catalogue tests inventory those
exceptions. This changes refusals, not success-response shapes or tool counts.

## Unreleased: `annotate_schematic` reports what it did, and numbers the way eeschema does (minor release)

`annotate_schematic` returned the string "Annotation complete." whatever it
had done, including nothing: two symbols that already shared a designator were
never candidates, the file was left byte-identical, and KiCad's netlister then
merged them into one component (#454). It also rewrote only the
`(instances …)` reference of a `?` symbol and left its `(property "Reference"
…)` behind, so KiCad and Konnect's own readers disagreed about the designator.

The response is now JSON, with the shared `outcome` envelope:

- `assigned` — one entry per `(uuid, unit, project, path, from, to)` that was
  written;
- `project` — the project whose instance records were annotated; `paths` —
  its sheet instances in the file; `duplicates_before` and
  `unannotated_before` — what the file looked like; `outside_project` —
  symbols whose instance records name only other projects, left untouched;
- `unresolved` — designator groups the tool will not decide for you, each with
  its `project`, `paths`, `uuids` and a `reason`;
- `written`, `dry_run`, `resolve_duplicates`, `remaining_unannotated`;
- `outcome.status` is `complete` only when the committed file, read back, has
  no `?` and no duplicate in the project; `partial` when `unresolved` is
  non-empty; `failed` when the tool refused before writing; `uncertain` when
  the write or the readback could not be proven.

A caller matching "Annotation complete." must update. No argument was renamed
or removed. Persistence conflicts return `mutation_outcome_uncertain` with an
`uncertain` outcome and `inspect_target` retry scope, not a no-write refusal:
the conditional writer can detect a conflict either before replacement or
after replacement during readback, without distinguishing that timing in its
error. Reload and inspect the schematic before retrying; applied work is not
known on this path and the response does not claim that nothing was written.
Three optional arguments are added: `resolve_duplicates` (default
false) renumbers all but the first of each group of separate parts sharing a
designator, in ascending X, which is what eeschema's "Reset existing
annotations" produced on the fixture; `dry_run` (default false) returns the
plan without writing; `project` (string) names the project whose instance
records to annotate.

References are unique across a project (KiCad's flat list), so numbers are
reserved per project across every sheet instance the file carries: a reused
sheet's instances each get their own number, and a designator shared across
instances is a duplicate unless it is the units of one package. Exactly one
project's instance records are annotated — the schematic's owning project (its
`.kicad_pro`, resolved the way #189 resolves ownership), else the only project
the file names, else `project` — and anything ambiguous is refused with the
candidates (`invalid_argument`, field `project`). Other projects' records are
never edited. Multi-unit parts are recognised from the embedded library
definition: units with the same definition and value, distinct within the
declared unit count, are one package. Unannotated units of one package get one
shared number; a shared designator that could be a package (a unit repeats, is
out of range, the values differ, or the definition is missing) is never
renumbered, even with `resolve_duplicates`, and is reported with a reason.
When the owning project is proven, the numbers used on its other sheets are
reserved by walking the sheet tree from the root (`other_sheets_consulted`
lists them; `other_sheets_unreadable` names any that could not be read), so a
child sheet annotated on its own never hands out a number the root owns.
Duplicates that already exist across sheets are not detected or renumbered
here; annotating a hierarchy from its root is tracked in #463.

Numbering now follows eeschema's Tools → Annotate defaults, measured on
eeschema 10.0.5 rather than assumed: ascending X per sheet instance, the first
free number for a prefix (a gap between `R1` and `R3` is filled; before, the
next number was always the maximum plus one), and `#`-prefixed designators
spelled `#PWR01`, `#PWR010`, `#PWR0100` as eeschema spells them (before:
`#PWR1`). Both places a designator lives are written.
## Unreleased: `rotate_schematic_component` carries field text round (patch release)

`rotate_schematic_component` wrote the symbol's new angle and nothing else.
A field's `(at …)` is an absolute sheet coordinate, not an offset from the
body, so Reference and Value stayed where the old orientation had put them:
a `Device:LED` placed horizontally and then turned to 90° kept its designator
2.54mm above the origin, which is the middle of the vertical body and the wire
into its anode (#612).

The turn now rotates each field's position about the symbol origin, so a
symbol placed unrotated and turned afterwards ends up field-for-field
identical to the same symbol placed at that angle outright — the placement
path has transformed its anchors since #101. A reflected body turns its fields
the opposite way, matching the rotate-then-mirror order a placement uses —
counting axes, not the token's presence, so `(mirror xy)` (two reflections, a
proper 180° turn) and `(mirror none)` turn the unreflected way.

A field's stored *angle* is unchanged, and deliberately so: KiCad adds the
symbol's rotation to it when drawing, so turning the angle here would draw the
text at twice the angle.

No argument and no response key changed. A caller that positioned a field by
hand keeps that offset, carried round with the body rather than reset — the
offset rotates, so its absolute coordinates change.
`reset_schematic_field_positions` remains the only tool that discards a manual
offset and puts fields back on their library anchors; it is also the repair
for sheets a previous version left behind, and it already accounted for
rotation.

## Unreleased: `trace_from_point` reports pins and junctions (minor release)

`trace_from_point`'s answer to "what is at this point" listed wires and labels
only. A component pin and a junction dot at the same coordinate were omitted,
and no `pins_here` or `junctions_here` key was present to be empty, so a caller
could not tell the two had been skipped (#539).

The response gains two arrays, always present:

- `pins_here` — every placed pin at the point, each carrying `reference`,
  `pin`, `pin_name`, `electrical_type`, `x` and `y`, spelled as
  `find_orphan_items` already spells them. Pins stacked on one point are all
  reported. Only the unit actually placed contributes, so a multi-unit symbol
  never answers with another unit's pins.
- `junctions_here` — every junction dot at the point, as `x`/`y`.

`x`, `y`, `net`, `wires_here` and `labels_here` are unchanged in name, shape
and content, and the `tolerance` argument governs the two new arrays exactly as
it governs the existing ones. A caller that reads only the old keys is
unaffected; one that treated the absence of `pins_here` as "no pin here" was
reading a key that never existed.

`tolerance` is now declared `exclusiveMinimum: 0` and refused with a structured
`invalid_argument` when it is zero, negative or not a number — previously any
value was accepted. `tolerance: -1` used to answer successfully with `net`
named and all four `*_here` arrays empty: the net comes from the shared net
graph, which resolves at its own fixed tolerance and never saw the argument, so
the response asserted a net at a point it also reported as bare. The argument
still does not reach `net`; what changes is that a value which can only produce
empty evidence is no longer answered. `find_orphan_items` already refused the
same input.

Hierarchical sheet pins and no-connect flags can also sit on a point and are
still not reported. The tool description now names the four kinds it does
report, and says so, rather than promising "what is at that point" in the
abstract.

## Unreleased: tool input schemas are enforced at dispatch (patch release)

Konnect now compiles and caches every advertised Draft 2020-12 tool-input
schema and validates calls before invoking either a domain handler or a
meta-tool. A malformed present option no longer looks like omission and cannot
silently select the option's default.

Calls newly return a structured `invalid_argument` naming the failing field
when they contain a wrong JSON type, a fractional value for an integer field,
a declared out-of-range value, or an unknown property inside an object that
explicitly declares `additionalProperties: false`. Nested fields use paths such
as `components[0].unit` and `graphics[0].colour`. Objects without a closed
schema remain open; this change does not invent new restrictions that the
served schema does not declare.

JSON numbers `2` and `2.0` both satisfy an integer schema; `2.7` does not.
Omitted optional arguments and their existing defaults remain compatible.
`add_schematic_component`, `batch_place_components`, and `replace_component`
now declare `unit >= 1`. `add_hierarchical_sheet` and `edit_sheet` now declare
and directly enforce `width > 0` and `height > 0`; refusals occur before a
schematic write or child-file creation. Correct the named field and retry.

Tool authors now get an immediate failure while constructing the catalogue if
an advertised schema cannot compile. Catalogue conformance tests cover schema
compilation, cached reuse, closed nested objects and unions, declared bounds,
wrong-typed options, integer-number compatibility, and no-write-on-refusal.

## Unreleased: placement preserves library Value and Footprint (minor release)

`add_schematic_component`, every entry of `batch_place_components`, and
`add_power_symbol` now copy the resolved library symbol's `Value` and
`Footprint` onto the placed instance (#506). Previously, placement derived
`Value` from the name after `:` in `lib_id` and always wrote an empty
`Footprint`, even when the embedded library definition already carried both.
KiCad's netlister reads the instance fields and does not fall back to that
embedded definition, so the old result could have the wrong value and no
`(footprint …)` node downstream.

The single and batch placement schemas gain optional `footprint` arguments.
Explicit `value` and `footprint` values win over the library defaults. An
explicit empty `footprint` therefore clears a library assignment. A library
whose Footprint is genuinely empty, such as the generic `Device:R`, remains
empty. If a malformed library omits Value, the historical symbol-name fallback
is retained.

The placed-file readback now binds and verifies both effective fields. The new
optional arguments are backward compatible. Existing response field names are
unchanged, but their `Value` and `Footprint` contents now match the library
rather than Konnect's discarded defaults.

## Unreleased: Windows discovers KiCad's IPC endpoint (patch release)

No tool, argument, or response field changed shape. What changes on **Windows**
is which path a hybrid tool takes, and therefore the value it reports in
`source`.

NNG maps `ipc://` to a named pipe there, which has no filesystem presence, and
discovery probed the candidate path as a file — so it never found anything.
A Konnect launched by an MCP client with no `ipc_address` and no
`KICAD_API_SOCKET` reported the transport unreachable even with KiCad running,
and every hybrid tool took its direct-file fallback while KiCad held the board
open (#529). Discovery now looks the same path up in the pipe namespace.

For a Windows caller this means:

- Tools that reported `source: "file"` with a `fallback_reason` of
  `transport_unreachable` now report `source: "ipc"` when KiCad is running with
  the API server enabled, and their edits go through KiCad rather than to the
  saved file.
- Live-only tools (`update_pcb_from_schematic`, `refill_zones`, the routing
  tools) stop refusing and start working.
- `get_installation_info` reports the discovered endpoint instead of a null one.

Nothing changes on Linux or macOS, where discovery already worked, and nothing
changes for any caller that set the address explicitly. Discovery still only
ever runs at startup, so a server launched before KiCad stays unresolved for its
lifetime — see `docs/TROUBLESHOOTING.md`.

## Unreleased: `check_clearance` adds explicit courtyard spacing (minor release)

`check_clearance` returned the straight-line distance between two footprints'
placement anchors under a description that said "physical clearance". Read as
copper-to-copper spacing, a `21.125` answer stood in for a courtyard gap of
about 3 mm (#410). Footprint size and shape were never considered.

Stage 1 changed nothing about the number and everything about what the response
says it is:

- `measurement: "anchor_to_anchor"` and `anchor_distance_mm` are added; the
  latter is the value `distance_mm` carried.
- `distance_mm` is kept, identical, as a **deprecated** alias, listed in a new
  `deprecated_fields` array so a consumer can see it without reading prose.
- `note` states in words that this is not pad, trace or courtyard clearance.
- The tool description and the directory row no longer claim clearance, and
  point to `run_drc` for the question the old description implied.

Stage 2 adds an optional `mode` argument. The compatibility default remains
`"anchor"`, so existing calls keep the same fields and number. The new
`"courtyard"` mode returns:

- `measurement: "courtyard_bbox_edge_to_edge"` and
  `courtyard_clearance_mm`, measured between the axis-aligned board-space hulls
  of the two transformed, authored courtyards;
- `geometry1` / `geometry2`, including each measured bbox and footprint
  rotation, plus `side1`, `side2`, and the actual `source` (`ipc` or
  `saved_file`);
- `overlaps: true` with a zero distance when the two same-side hulls overlap;
  touching hulls have zero distance and `overlaps: false`;
- a structured unavailable result when either authored courtyard is absent or
  unreadable. Pad and anchor fallbacks are deliberately not substituted;
- `reason_code: "opposite_board_sides"` and `applicable: false` for footprints
  on opposite sides, rather than presenting their projected bboxes as a
  placement collision.

Both modes read a read-only IPC serialization when the requested board is open
in KiCad and otherwise read the saved file. This remains a placement-spacing
tool, not an electrical-clearance oracle: run `run_drc` for copper clearance.
For non-cardinal footprint rotations, the reported bbox is the conservative
axis-aligned hull of the rotated courtyard artwork.

`distance_mm` remains available only in `anchor` mode as a deprecated alias;
this additive release does not remove it. This terminal stage closes #410.

## Unreleased: `update_pcb_from_schematic` reports an unassigned footprint (minor release)

`kicad-cli sch export netlist` writes no `(footprint …)` node for a symbol whose
`Footprint` property is empty, and the sync required one for every component.
One footprint-less symbol — a legitimate state for a generic `Device:R` whose
package has not been chosen yet, and until #506 every symbol Konnect itself
placed — failed the whole sync with *KiCad netlist node is missing footprint*,
naming no component and blocking every other one (#507).

Such a component is now **reported, not fatal**, the way eeschema's own Update
PCB dialog says "footprint not assigned" and continues:

- `coverage.unassigned_footprint` — a `{planned, applied}` count pair beside
  `skipped_by_flag`.
- top-level `unassigned_footprints` — one entry per component: `reference`,
  `value`, `lib_id` (from the export's `libsource`, when present), `symbol_path`,
  and `board_state`: `absent` (nothing is added; the part is not counted under
  `footprints_added`) or `kept` (a footprint with that identity or reference
  already exists on the board and is left exactly as it is — it is counted as
  matched, so it does not appear under `board_only_preserved`).
- A wired pin of such a component is dropped from the plan's net assignments,
  since there is no pad to carry it. Its saved `on_board` / `in_bom` flags
  still apply.

A schematic whose every component is unassigned is a `noop` that still names
them, and a genuine conflict still clears `changes` while keeping the list.

Both additions are additive; `status`, `changes`, `diagnostics` and every
existing count keep their names and meanings. No argument was renamed or
removed.

## Unreleased: IPC health responses say why KiCad did not answer (minor release)

`check_kicad_ui` and `open_project` gain an `ipc_failure` field (#532). It is
`{ "kind", "message" }` when a failure kind was established, where `kind` is
one of `not_configured`, `no_listener`, `access_denied`, `handshake_failed`,
`transport_error`, or `request_failed`. `request_failed` means the request
did not complete and may have reached the endpoint: an explicit KiCad error
status in `message` proves receipt, a receive timeout or malformed reply does
not. `access_denied` means the operating system refused this account; it does
not prove who owns the endpoint. Before this, every one of those
surfaced only as `ipc_responsive: false` or `ipc_available: false`, so a KiCad
that was listening but refused this account looked exactly like one that was
closed.

`ipc_failure: null` means **no failure kind was established**. That happens in
two cases: the Ping succeeded with `AS_OK`, or `check_kicad_ui`'s own
`timeout_seconds` deadline expired before the Ping finished. The second case
still reports `timed_out: true`. A listener that accepts but never negotiates
takes NNG's 10-second limit to report `handshake_failed`, longer than the
default `timeout_seconds` of 5.

No existing field was removed or renamed. Two existing values change wording:

- `open_project`'s `message` for a KiCad that did not answer now depends on the
  kind. Before, every unanswered call returned "KiCad IPC is not reachable.
  Start KiCad and enable the IPC API, or work in file-only mode." That message
  is kept for `not_configured`, `no_listener`, and `transport_error`. The other
  three kinds return:
  - `access_denied`: "The KiCad IPC endpoint refused this account, likely a
    different account or a restrictive ACL; run Konnect as the same
    operating-system user as KiCad. See ipc_failure."
  - `handshake_failed`: "A listener at the KiCad IPC address did not complete
    NNG's handshake, so it is probably not KiCad; see ipc_failure."
  - `request_failed`: "The KiCad IPC request did not complete and may have
    reached the endpoint; a KiCad status in ipc_failure proves receipt, and
    KiCad may still be starting."
- An IPC tool whose dial fails now says in its error text why the dial failed
  ("Nothing is listening there…", "…it refused this account…", "…did not
  complete NNG's handshake…"), instead of one sentence listing every possible
  cause. Callers classifying these errors by type are unaffected. Callers
  matching the old text must update.

## Unreleased: atomic validation for schematic edits (minor release)

`edit_schematic_component`, `add_component_annotation`, and
`group_components` now parse and semantically validate the exact prospective
command result before committing it. A missing UUID, wrong reference, unit,
library, hierarchy path, position, rotation, mirror, requested property, or
field-text placement returns `stale_target` while leaving the schematic
byte-for-byte unchanged. `edit_sheet`, `move_sheet`, `import_sheet_pins`,
`add_sheet_pin`, `edit_sheet_pin`, and `delete_sheet_pin` use the same contract:
their prospective document must contain exactly one sheet with the bound UUID
and its complete serialized state must match the edited intent. `delete_sheet`
must instead prove that the bound sheet UUID is absent. A mismatch refuses the
operation before writing.

Committed-file readback remains an independent backstop. If that second
observation cannot load the schematic or cannot prove the requested component
or hierarchy state, every tool listed above now returns the new structured
error kind `mutation_outcome_uncertain`, carrying `operation`, `path`, and
`reason`. The message explicitly says the file may have changed and must be
reloaded and inspected before retrying. It does not return `stale_target`,
because that kind is used for a pre-commit refusal whose no-write result has
been established.

No tool or argument was renamed or removed. The new error shape is an additive
public response change and is planned for the next minor release.

## Unreleased: `get_netclasses` names the patterns that fit no net (minor release)

`get_netclasses` reported `orphan_patterns` — patterns naming a class that
does not exist — but a pattern whose class exists and which fits no net on
the board was invisible: the class simply governed nothing, and the caller
had to subtract `matched_nets` from `patterns` by hand, which on a class with
several patterns does not even say which one is idle. That is the usual trace
of a renamed net, a pattern carried over from another board, or a glob that
never fitted the net's real name.

One additive response field, `unmatched_patterns`, lists those patterns in
the shape of the project file (`{ "pattern", "netclass" }`), the same shape
as `orphan_patterns`. A pattern is listed in one of the two, never both.
The nets are the ones the tool already reads, so `board_source` applies.
When they are unavailable the field is `null` rather than `[]`, because an empty list
would claim every pattern matched; `nets_source` carries the reason, as
before. The `sources` map gains a matching `unmatched_patterns` key:
`"derived"` when the field was computed from `patterns` and `board_nets`,
`"unavailable"` when it is `null`. Nothing is renamed or removed.

## Unreleased: mirrored schematic placement (minor release)

`add_schematic_component` and every entry of `batch_place_components` accept a
new optional `mirror`, and the schematic component responses gain two boolean
fields. Nothing is renamed or removed, and omitting `mirror` reproduces the
previous behaviour exactly: no `(mirror …)` token is written and the symbol is
placed upright.

`mirror` uses the file format's own vocabulary — `"x"`, `"y"` or `"none"`.
`"x"` negates screen-Y and `"y"` negates screen-X, which is eeschema's meaning
for the tokens it writes, and `"none"` is the explicit spelling of unmirrored,
which KiCad records by omitting the token rather than writing one. There is
deliberately no way to ask for both axes: KiCad stores at most one mirror flag
per symbol and reflecting both is rotation 180, so a pair of booleans would let
a caller request a state the format cannot hold. Mirroring is applied after
rotation, and it does not substitute for rotation 180 on a symbol whose pins
are not symmetric — 180 keeps every pin's coordinates correct but reverses
their visual order along the body.

Any other value is refused rather than dropped. `add_schematic_component`
returns `invalid_argument` naming `mirror` and writes nothing;
`batch_place_components` refuses only the offending entry, reporting it in
`errors` and placing the rest, as it already does for every other per-entry
problem. A caller who misspells the axis is asking for a reflection, so placing
the symbol upright and reporting success is the failure this argument exists to
end.

A placement's field anchors follow the mirror. `Reference` and `Value` are
positioned through the same transform as the symbol body, which previously
hardcoded an unmirrored frame, so a mirrored symbol's field text sat on its
unmirrored side (#101).

Responses add `mirror_x` and `mirror_y`, at the top level and in each `units[]`
entry, for every tool that shares the committed-file component readback:
`add_schematic_component`, `batch_place_components`, `add_power_symbol`,
`edit_schematic_component`, `move_schematic_component`,
`rotate_schematic_component` and `add_component_annotation`. Both are read from
the reparsed committed schematic beside `x`, `y`, `rotation`, `lib_id` and
`units[].field_placements` — never echoed from the request — and the requested
axis is bound as placement intent, so a reflection that did not reach the file
refuses with `stale_target` rather than reporting success. The mutations that
do not change a reflection bind the axis the file already carries, which makes
them assert they left an existing one alone; `add_power_symbol` binds none,
because a power symbol is placed upright.

No tool mirrors an already-placed symbol: changing a placement's reflection
still means deleting it and placing it again. This additive change is planned
for the next minor release; no tool or argument was renamed or removed.

## Unreleased: DRC checks schematic parity on every run (minor release)

`run_drc`, `get_drc_violations`, `run_design_review`, `validate_for_manufacturing`
and `export_manufacturing_package` all run `kicad-cli pcb drc` through one
path, and that path never passed `--schematic-parity`. KiCad gates the parity
test behind that flag; without it, KiCad 10 still writes the `schematic_parity`
key as an *empty* array, so the parser from #245 read "never asked" as
"checked, none found" and every board reported parity `0` (#516). The flag is
now always sent.

Two visible consequences:

- **`schematic_parity` becomes non-zero on boards that reported `0`**, and the
  review and readiness verdicts that fold DRC in change on them. A board whose
  footprints disagree with its schematic — KiCad's own `ecc83` demo included —
  now reports `footprint_symbol_mismatch` / `missing_footprint` /
  `extra_footprint` items under `schematic_parity` and is no longer `READY` /
  `LOOKS GOOD` on that evidence.
- **`null` keeps meaning "not checked", and gains a reason.** With the flag on
  and no root schematic for the board's project, kicad-cli exits 0, prints
  *Failed to fetch schematic netlist for parity tests* to stderr, and writes an
  empty array — the same silent zero, one layer down. Konnect reads that
  statement and reports `schematic_parity: null`, lists it under
  `categories_not_reported`, and adds `schematic_parity_diagnostic` quoting
  KiCad's statement and naming the root schematic the test reads: the one
  sharing the board's file stem, i.e. the board's own project's root. A
  project of a different name beside the board is not consulted, because KiCad
  does not consult it either. A non-empty parity array is always kept as
  KiCad's evidence, whatever that lookup says. Review and manufacturing
  diagnostics carry the same reason.

`schematic_parity_diagnostic` is additive and absent when parity was checked
or when the kicad-cli never reported the category at all. No tool, argument, or
existing field was renamed or removed.

## Unreleased: `add_mounting_hole` uses KiCad's shipped footprint names (minor release)

`add_mounting_hole` wrote `MountingHole:MountingHole_{drill:.1}mm`. KiCad 10
ships no plain `MountingHole_3.2mm` — 3.2 mm exists only as the M3 family — and
spells round sizes without a decimal (`MountingHole_3mm`), so the default call
and every integer size produced a name no stock KiCad resolves (#462).

The lib_id now comes from a table of the footprints KiCad 10 ships (`3.2` →
`MountingHole_3.2mm_M3`, `3` → `MountingHole_3mm`, `4.3` →
`MountingHole_4.3mm_M4`, …), and a drill with no shipped footprint is refused
with `invalid_argument` on `drill_diameter` listing the shipped sizes, before
anything is written. When `MountingHole.pretty` resolves from the machine
(project or global `fp-lib-table`, or a discovered install), the hole placed is
KiCad's own library footprint, as `place_component` would place it; otherwise
Konnect's unplated-hole geometry is written under the shipped name. That
geometry's pad now equals the drill (no `+0.5` annulus), matching KiCad's plain
`MountingHole_*` footprints.

Results add `geometry` (`"library"` or `"inline"`) and, for inline geometry,
`geometry_note`. The `footprint` field is now read back from the saved board
rather than repeated from the request. No tool or argument was renamed or
removed; `drill_diameter` keeps its default of 3.2.

## Unreleased: DRC item ownership (minor release)

`run_drc` and `get_drc_violations` now say what owns each item of each
violation. Every item in `violations`, `unconnected_items`, and
`schematic_parity` gains up to four additive fields:

- `ownership_status`: `resolved`, `uuid_missing`, `not_found`, `ambiguous`, or
  `unavailable`.
- `owner`: `{"kind":"board"}` or a footprint owner with its reference and UUID
  when resolved; `null` for every unresolved state.
- `item_kind`: the board node head when uniquely resolved.
- `layer`: the item's single layer when uniquely resolved.

Ownership is derived only from exact UUIDs in the saved `.kicad_pcb`; it is
never inferred from KiCad's prose. Duplicate UUIDs are `ambiguous` rather than
resolved according to file order. If the saved board cannot be reread or
parsed, every item is marked `unavailable` and the report adds
`ownership_diagnostic` with the reason, while retaining all original DRC
findings.

Footprint ownership does not make a finding false. Footprint-owned `Edge.Cuts`
is fabrication geometry; ownership identifies whether the board or footprint
definition is the likely repair location. KiCad's existing `description`,
`pos`, `uuid`, `severity`, and `rule` fields remain unchanged.

## Unreleased: `create_symbol` draws a symbol body (minor release)

`create_symbol` accepts `graphics`, an array of drawing primitives, at the top
level beside `pins` and per unit inside `units[]`. The vocabulary is
`set_footprint_graphics`'s — `line`, `arc`, `rect`, `circle`, `poly`, with points
as `{x, y}` and `stroke_width_mm` — generated for both tools by one function, so
the two domains cannot drift. Only `fill` differs: a symbol adds KiCad's pale
`background`, which is what the stock libraries use for a body box.
`set_footprint_graphics`'s own schema is unchanged.

**Whether the key is present is itself the contract, and `[]` is present.**
Omitting `graphics` keeps the existing behaviour exactly: the automatic body
rectangle is sized to the pin names, and pins are slid out to the edge it
computes. Supplying `graphics` suppresses that body for that unit — including
`graphics: []`, which asks for a symbol with no body at all and cannot be
expressed any other way. Supplying it also means pin `x`/`y` are written exactly
as given rather than moved, which is the reason the feature exists.

Two consequences follow for callers who combine `graphics` with older arguments:

- A `glyph` on a unit that also supplies `graphics` is not drawn; the response
  carries a warning saying so, rather than discarding the request silently.
- A triangular `glyph` (op-amp, buffer, inverter, schmitt) carrying power pins
  normally moves them to a generated rectangular power unit, because the
  triangle's apex has no room for their names. **With `graphics` supplied that
  split no longer happens**, since a body the caller drew has whatever room they
  gave it, and moving the pins would overwrite the coordinates they supplied. A
  caller relying on the split must omit `graphics` for that unit.

`units[].body` reports `"graphics"` when geometry was supplied, alongside the
existing `"rectangle"` and glyph names. No tool, argument, or existing response
field was renamed or removed.

**Four request shapes that previously returned success now fail**, because each
wrote something other than what was asked for:

| request | before | now |
|---|---|---|
| `rect`, `circle` or `poly` with no `fill` (schema-required) | `(fill (type none))` written | `invalid_argument` naming `graphics[i]` |
| any primitive carrying a key outside its schema | key ignored, the rest drawn | `invalid_argument` naming `graphics[i].<key>` |
| a pin with no numeric `x`/`y` in a unit supplying `graphics` | pin written at `(0 0)` | `invalid_argument` naming `units[i].pins[j].x` |
| `graphics` present but not an array | read as absent; automatic body and success | `invalid_argument` |

Nothing is written to the library file in any of those cases. Callers that
depended on the defaults must now send `fill`, drop the extra key, or supply the
pin coordinates. This additive argument and these refusals are planned for the
next minor release.

## Unreleased: `estimate_cost` and `validate_for_manufacturing` count copper structurally (minor release)

Both tools counted copper layers by finding the substring `signal)` in the
board text, which misses every `power`, `mixed` and `jumper` copper layer and
quoted a six-layer board as two-layer (#461). Both now read the `(layers …)`
table through the same function `get_board_info` uses, so the three tools
report one number for one file.

`estimate_cost` keeps its optional `layers` argument as the count to quote at.
Two additive response fields make an override visible instead of silent:
`board.board_copper_layers` (what the file declares) beside the existing
`board.copper_layers` (what was priced), and a top-level `warnings` array that
names the discrepancy when they differ, or states that the file declares no
copper layers at all. Omitting `layers` now prices at the board's declared
count rather than a substring count clamped to a minimum of two; a board with
no `(layers …)` table reports `0` and a warning rather than an invented `2`.
`validate_for_manufacturing`'s `board_info.copper_layers` changes value on any
board with non-`signal` copper; its shape is unchanged.
## Unreleased: schematic nets resolve by identity (minor release)

One electrical net can carry several names — a rail named by a `+3V3` power
symbol that also has a `VCC` label, a local label on a net that also carries a
global one — and KiCad nets a sheet by name as well as by wire, so two segments
each carrying a `SIG` label are one net. The shared net graph now joins
same-named points, and every audit compares net *identity* rather than a net
name. Where a name is reported it is the one KiCad's netlister would choose:
global label, then power symbol, then local label, then hierarchical label,
ties broken on the name ascending.

Two response shapes change meaning:

- `audit_power_rails.power_nets` lists one entry per **net**, named the way
  KiCad names it. It previously listed one entry per name, so a rail named by
  both a power symbol and a label appeared twice, as did a rail named by two
  power symbols on separate stubs. `summary`'s rail count follows. A consumer
  counting rails gets a smaller, truer number; one matching a specific string
  should match the KiCad name, since an alias may no longer appear.
- `get_connected_items.nets` is sorted and deduplicated, where it was in
  `HashSet` order. Its `labels` array now carries every label on the queried
  component's nets rather than only those spelling a net its winning way, and
  its `wires`/`connected_components` now include items on a net that carries no
  label at all, which were omitted entirely.

Two more tools change what they report, through the shared graph rather than
through any code of their own:

- `find_shorted_nets` keys off the same label-to-root relation, so a net
  carrying more than one name is now reported as a short. On a sheet where a
  rail is named by a power symbol and labelled for readability, that is a new
  finding per such net — five on this change's own fixture (`+3V3`/`ALT`/`VCC`,
  `RETURN`/`GND`, `SYS`/`+5V`/`PULLUP`, `AAA`/`ZZZ`, `MIX`/`MIX_H`), reported as
  one group per net rather than one per pair. It is the same condition KiCad's
  own ERC reports as `multiple_net_names`, and the tool description now says so.
- `points_on_net(name)` resolves the whole merged net, so `get_net_components`,
  `get_net_connections` and `count_net_connections` return the complete net for
  any name on it. Querying an alias — `VCC` on a rail KiCad calls `+3V3` —
  returns everything on that rail rather than the segment the alias sits on.

Findings change with them, in the direction of fewer false positives:
`audit_decoupling`, `audit_power_rails` and `audit_connections` no longer report
a decoupled rail as undecoupled, a rail twice, or a fitted pull-up as missing
when the capacitor or resistor sits on another segment of the same net. The
ground skips read every name on a rail, so a `GND` net that a global label
renames is skipped rather than reported as an undecoupled power rail.

`net_at`-backed reporting — `get_pin_net`, `get_component_nets`,
`trace_from_point`, `export_netlist_summary` — returns a stable name across
processes. For a net with one name the answer is unchanged; for a net with
several, callers that happened to see an alias now always see the KiCad name.

No tool, argument, or response field was renamed or removed. These changes are
planned for the next minor release.

## Unreleased: `find_single_pin_nets` counts pins, not labels (minor release)

`find_single_pin_nets` counted label instances per net name, so an ordinary net
— one label on a wire reaching two or more pins — was reported, and a genuine
single-pin net disappeared as soon as it carried a second label. Membership now
comes from the shared net graph: a net is reported when it reaches **at most one
pin**, zero included, since a label whose net reaches nothing is the orphan label
and the deleted-component stub the tool is sent looking for. Hierarchical sheet
pins count as pins; a power symbol's own pin does not, or the rail reaching
exactly one component pin would be hidden.

Every existing field remains with its existing meaning: `single_pin_net_count`,
and per net `net`, `x`, `y`, and `type`. `type` is still the kind of the *first*
label found, so a consumer matching on it is unaffected.

Results add five fields:

- `pin_count` — pins the net reaches, `0` or `1` for a reported net.
- `label_count` — label instances naming it, the value the old membership rule
  used. A net with no label at all is a different smell, so the count is kept.
- `pins` — the reached pin, as a one-or-zero-element array of the same
  `component_pin` / `sheet_pin` objects the other connectivity tools return.
- `label_types` — every distinct label kind naming the net, sorted. Local labels
  are extracted first, so a net carrying both a local and a global label reports
  `type: "NetLabel"` and says nothing about the global one; this field does.
- `cross_sheet_unverified` — true when any label naming the net can carry it off
  this sheet (global, hierarchical, or a power symbol). The answer is per sheet,
  and a flagged net is a lead rather than a finding. Such nets are still
  reported: a rail reaching one pin on this sheet is worth showing.

**`single_pin_net_count` changes meaning**: it now counts nets reaching at most
one actual pin, not nets named by exactly one label instance. A consumer reading
it as a defect count gets a smaller, truer number and needs no migration; one
that had learned to ignore this tool's noise can stop. No consumer can keep the
old set, since it was wrong in both directions.

No tool, argument, or existing response field was renamed or removed.

## Unreleased: guarded PCB file fallback reports its observed reason

Hybrid PCB mutation tools may use their existing direct-file fallback when
KiCad IPC is unreachable or when a reachable KiCad positively reports that the
requested board is not open. A successful file-path result now includes
`fallback_reason.kind` (`transport_unreachable` or `board_not_open`) and
`fallback_reason.message`; its warning is derived from that same observation.
Existing `source: "file"` and operation-specific fields remain unchanged.

If KiCad answers but any relevant open PCB document identity is empty, bare,
malformed, unresolved, duplicated, or otherwise prevents a complete comparison,
the tool fails closed with structured error kind `ambiguous_open_board` and the
requested `path`. No IPC mutation or file mutation is attempted. Callers should
make KiCad's open documents identifiable, then retry; they must not treat this
error as permission to edit the saved file directly.

## Unreleased: `score_placement` reports interface filter caps (minor release)

`score_placement`'s decoupling deduction no longer fires on a capacitor placed on
a connector's own pins for cable/EMI filtering (#411). A cap beyond its value
family's limit from the nearest shared-net IC is exempted only when a `J*`
connector carries **every** net that cap carries and its courtyard edge is within
that same limit of the cap's center. The cap must be on the connector's face,
unless the connector's pads carrying those nets reach both copper faces — a
plated through-hole pin, not an SMD one.

Results add `interface_filter_caps`: one entry per exempted cap, with
`reference`, `value`, `connector`, `connector_distance_mm`, and `limit_mm`. It is
evidence rather than a score — an exempted cap deducts nothing, and a waiver that
vanished silently would be indistinguishable from a check that never ran. The
array is empty on boards without such caps.

No tool, argument, or existing response field was renamed or removed. This
additive response field is planned for the next minor release.

## Unreleased: type-safe trace deletion (minor release)

`delete_trace` now accepts only a UUID observed in the requested live board's
trace-segment inventory. Via, zone, graphic, footprint, missing, and stale UUIDs
return `stale_target` before `DeleteItems` is sent. A successful call reads the
same board again and refuses success if the segment remains.

The existing `deleted_uuid` field remains, but it is now derived from the
observed segment rather than echoed from the request. Results add
`deleted_type: "trace_segment"`, the observed net/layer/width/endpoints under
`preimage`, and `postcondition: "absent_from_trace_readback"`. No argument or
tool was renamed or removed.

## Unreleased: schematic field text placement (minor release)

`edit_schematic_component` accepts two new optional arguments and returns one
new response field. Nothing is renamed or removed, and omitting both arguments
reproduces the previous behaviour exactly.

`field_placements` is an object keyed by field name — `Reference`, `Value`,
`Footprint`, or any custom property — whose entries each set any of `x`, `y`,
`rotation` and `hide`. An omitted member leaves that aspect as the committed
file holds it, so moving a field cannot change its visibility and hiding one
cannot move it. Coordinates are absolute schematic millimetres as KiCad stores
them, not offsets from the symbol body, and they are not snapped to the 1.27 mm
grid that component placement applies.

Because a field position is absolute it belongs to one placement, so `unit`
names which placed unit `field_placements` applies to. It is required when `x`
or `y` is given and the component has more than one placed unit; that request
is refused rather than writing one coordinate to every unit, which would stack
a multi-unit part's field text on a single point. `hide` and `rotation` without
a coordinate apply to every placed unit when `unit` is omitted.

Visibility is read in both forms KiCad writes: `(hide yes)` as a direct child
of the property, which is what `lib_symbols` definitions carry, and nested
inside the property's `(effects …)`, which is what KiCad writes on a placement.
Writes use the direct-child form; KiCad 10.0.6 treats the two identically.

`units[].field_placements` reports each field's `x`, `y`, `rotation` and `hide`
**as observed in the committed file**, not as requested, and is present for
every property carrying an `(at …)`. Every requested placement is first
compared against the prospective command result; a mismatch returns
`stale_target` without writing. The committed file is checked again before
success is reported. Failure of that second observation returns
`mutation_outcome_uncertain`, explicitly naming the file that may have changed.

A malformed existing placement is refused before anything is written.
`(at …)` is parsed positionally and must carry finite numeric x and y, and a
finite rotation when a third value is present; a placement with more values
than that is refused too. Previously an unparseable token was dropped and the
remaining values shifted left, so a rotation-only edit could commit a position
the file never held.

This additive change is planned for the next minor release; no tool or argument
was renamed or removed.

## Unreleased: committed schematic component mutation readback (minor release)

Schematic component placement, batch placement, field edits and renames, moves,
rotations, annotations, and grouping now bind the selected symbol UUIDs before
writing and build their success responses from one reload of the committed
schematic. Existing response fields remain. Results add observed identity and
placement evidence including `schematic`, `reference`, `uuid`, `lib_id`,
`unit_count`, `units`, `fields`, coordinates, rotation, and instance paths or
references where applicable. Grouping returns the same evidence per component.

Success additionally requires every bound unit's observed unit number, library
ID, project/hierarchy paths, x/y, rotation, and property values to match the
preselected target plus the intended mutation. Placement compares requested
Reference/Value, library and unit, and its tool's coordinate rules (component
placement snaps to 1.27 mm; power placement retains requested coordinates).
Edits preserve the other bound values; moves preserve relative unit positions,
and rotations preserve relative unit angles. Coordinate/angle comparisons allow
only serialization rounding below 0.000001 mm/degrees.

Missing, malformed, stale-revision, or wrong-document identities refuse with
`stale_target`, including mismatched intended values, before edits,
annotations, or grouping are committed. Component-target
resolution and committed readback reject duplicate UUID, reference/unit,
property, or instance identities and conflicting project, instance-unit,
or cross-unit hierarchy records
with the new `ambiguous_target` kind and include their candidates whenever
Konnect cannot prove one top-level symbol per bound UUID and one logical
reference across its units. A post-commit verification failure from edits,
annotations, or grouping returns `mutation_outcome_uncertain`, so inspect and
reload the named schematic before retrying. A move commits the symbol placement
before a separate junction-reconciliation write; if that second write or final
readback refuses, the move can already be durable. This additive response
change is planned for the next minor release; no tool or argument was renamed
or removed.

## Unreleased: connectivity-safe component deletion (minor release)

`delete_schematic_component`, `batch_delete`, and
`batch_delete_schematic_components` now resolve a complete logical component
before writing, remove only no-connect markers owned exclusively by deleted
pins, and reconcile junctions only at affected pin endpoints. Wires and labels
remain, matching KiCad's plain-delete behavior. Selecting one placed-unit UUID
through `batch_delete` deletes every placed unit of that reference.

The existing single-delete fields (`deleted`, `deleted_units`) and batch fields
(`deleted_count`, `deleted`, `errors`) remain. Single-delete results add
`deleted_unit_uuids`, plus count-and-UUID evidence for removed no-connects and
added or pruned junctions. Batch results add `deleted_components` (including
each reference's observed unit count and UUIDs), `deleted_item_uuids`, and the
same connectivity evidence fields. These values come from reloading the
committed schematic rather than echoing requested selectors.

Missing, protected, malformed, stale, wrong-document, or editor-locked targets
refuse with `stale_target` before a write. Duplicate UUID or reference/unit
identities refuse with `ambiguous_target` when Konnect cannot prove a unique
safe deletion. A post-write readback
that still observes a selected reference or UUID also returns `stale_target`;
inspect and reload the saved schematic before retrying because that refusal can
follow a committed write. This additive response change is planned for the next
minor release; no tool or argument was renamed or removed.

## Unreleased: complete schematic placement instances (minor release)

`add_schematic_component`, `batch_place_components`, and `add_power_symbol`
preserve every instance path when the saved root reuses a child schematic.
Existing inputs and response fields remain. Placement results now include
`schematic`, `project`, `instance_paths`, and observed symbol fields (`uuid`,
`added`, `reference`, `value`, `x`, `y`, `rotation`, `unit`). Batch results put
these fields in each `placed` entry; power placement retains `added_power` and
`junctions_added`. Values come from reloading the committed file.

Missing, foreign, duplicate, malformed, or obsolete saved instance paths,
references, or units return `stale_target` with `target` and `reason` before
placement writes. Repair the saved hierarchy and its complete symbol instance
metadata before retrying. Ambiguous
project ownership continues to use the existing `conflict` kind from #189.
If post-write readback cannot verify the target or symbol, `stale_target` may
follow a committed write: inspect/reload the file before retrying to avoid a
duplicate placement. This observes saved files only and does not claim an
atomic snapshot of the complete hierarchy or unsaved editor state.

See [Schematic project ownership](PROJECT_OWNERSHIP.md#placement-instance-validation)
for the acceptance matrix and limits. This additive response change is planned
for the next minor release; no tool or argument was renamed or removed.

## Unreleased: schematic ownership conflicts (minor release)

Symbol-loading operations and ERC root detection now refuse unproven or ambiguous
ancestor project ownership with the existing `conflict` kind. Previously, some
of these cases silently inherited unrelated libraries or treated the schematic
as projectless. `error.paths` names the schematic directory and every candidate
root. Restore the saved hierarchy or separate the independent document from the
unrelated project before retrying. Loose schematics with no candidate project
and adjacent library-table authority remain supported. See
[Schematic project ownership](PROJECT_OWNERSHIP.md) for the behavior and limits.

## Unreleased: Rust Specctra export is the default

`export_specctra_dsn.native_bridge_mode` now defaults to `disable`, so an
omitted value always selects the Rust/IPC exporter. This keeps the default path
free of Python and SWIG and makes its KiCad 11 direction explicit.

KiCad 10 users who deliberately want the authenticated ActionPlugin bridge can
pass `prefer` (use the native export when available, otherwise Rust) or
`require` (refuse when the native bridge is unavailable). No tool or argument
was removed.

## Unreleased: JLCPCB CPL uses native pad-box midpoints

JLCPCB assembly packages now require the requested board open in KiCad with IPC
enabled. `Mid X`/`Mid Y` use the union of KiCad's native board-space pad boxes,
then apply the existing correction policy. Board exports share one stable live
snapshot without saving the editor. Missing pad geometry or concurrent edits
refuse export before creating output. Other manufacturers and no-assembly
exports are unchanged. Review legacy anchor-compensation offsets to avoid double
correction; see [coordinates and evidence](JLCPCB_CPL_CORRECTIONS.md#matching-and-coordinates).

## Unreleased: JLCPCB manufacturing files use vendor-ready names and schema

`export_manufacturing_package(fab_house="jlcpcb", include_assembly=true)` now
publishes `BOM-<project>.csv` and `CPL-<project>.csv` instead of `bom.csv` and
`positions.csv`. The CPL contains JLCPCB's documented `Designator`, `Mid X`,
`Mid Y`, `Layer`, and `Rotation` columns rather than KiCad's native position
headers. The existing `files_generated.type="pick_and_place"` discriminator is
unchanged.

JLCPCB assembly exports require `position_units="mm"`. Grouped BOM references
are individually enumerated and DNP parts are excluded from both the BOM and
CPL. A malformed CPL, compressed BOM range, or BOM/CPL designator mismatch
returns an incomplete/error result instead of an upload instruction. Generic
and other-fabricator exports retain the existing `bom.csv`/`positions.csv`
names, inclusion policy, and KiCad-native position schema.

JLCPCB CPL rotation and position corrections are now applied after KiCad's
native geometry export. The optional `jlcpcb_cpl_corrections_path` input points
to a versioned project JSON policy; exact designator overrides take precedence
over the first matching project footprint prefix, which takes precedence over
Konnect's independently verified built-in rules. See
[JLCPCB CPL corrections](JLCPCB_CPL_CORRECTIONS.md) for the policy schema.

The response adds `placement_orientation` at the top level and on the
`pick_and_place` artifact. It records policy provenance, each applied rule with
before/after values, and every unmatched footprint. Its status is always
`PREVIEW_REQUIRED` and `physical_validation` is always `false`: a structurally
complete package is not evidence that JLCPCB's selected component models are
physically aligned. Inspect every part in Component Placements before ordering.

## Unreleased: remove inputs that never affected an operation

The following optional inputs were advertised but never read by their handlers.
Keeping them would let a client believe a request was honoured when the result was
identical without it.

| Removed input | Migration |
|---|---|
| `import_sheet_pins.project_name` | Omit it. Importing hierarchical labels as sheet pins does not modify project-instance paths. |
| `refill_zones.zones` | Omit it. KiCad IPC refills every zone on the active board and exposes no per-net selector. |
| `run_drc.tests` | Omit it. `kicad-cli pcb drc` runs the complete configured ruleset. Configure rules/waivers in KiCad; `severity` and `limit` only filter Konnect's returned report. |
| `audit_decoupling.board` and `audit_decoupling.max_distance_mm` | Run `audit_decoupling(schematic)` for net-connectivity coverage, then use PCB placement/clearance inspection for physical capacitor distance. The audit never measured PCB distance. |
| `export_manufacturing_package.quantity` | Omit it from export. Manufacturing files are quantity-independent; pass `quantity` to `estimate_cost` for pricing context. |
| `validate_for_manufacturing.schematic` | Run the board validator without it. Use `check_bom_health(schematic)` for the separate schematic/BOM review. |
| `estimate_cost.schematic` | Omit it. The estimator counts placed board footprints, which are the components relevant to assembly pricing. |
| `move_connected.*` (all parameters) | The tool now refuses unconditionally: it never implemented the connected move and silently delegated to a plain symbol move while reporting connections preserved (#315). Use `move_schematic_component`, then re-route the affected nets. The parameters return when the wire-carrying move is actually built. |

These removals narrow the schema to behavior Konnect can verify. They do not change
the generated files or analysis because the removed values had no implementation.

## Unreleased: `flip_component` on an open board uses KiCad 10.0.6's native `FlipItems`

`flip_component` previously refused unconditionally whenever KiCad was
reachable, because the vendored IPC protocol had no footprint-flip command
(#604). KiCad 10.0.6 added a native `FlipItems` command, so a board that is
open live in KiCad **10.0.6 or newer** now flips through that command inside
one KiCad undo transaction — the same transform the GUI's **F** key performs,
including the footprint's 3D-model offset/rotation — and reports
`"source": "ipc"`. Konnect never saves the board on this path.

A reachable KiCad older than 10.0.6 (or any endpoint without the handler)
answers `AS_UNHANDLED`; Konnect reports this as a structured
`unsupported_capability` error naming the observed KiCad version and the
10.0.6 requirement, rather than falling back to editing the file. A mutation
that appears to succeed but whose fresh post-flip readback cannot confirm the
result returns a distinct `mutation_outcome_uncertain` error instead of either
success or a plain failure — inspect the board in KiCad and reconcile before
retrying.

The **closed-board** file fallback is unchanged and only reachable when no
live KiCad holds the named board at all: it keeps refusing any footprint whose
3D model carries a non-zero `offset.y`, `rotate.x`, or `rotate.y`, since
reproducing KiCad's own 3D-model flip transform for that path remains out of
scope. `flip_component`'s tool description and `BoardAccess` classification
changed from "requires a closed board" to live-preferred-with-fallback to
reflect this; existing closed-board callers are unaffected.

## Unreleased: `add_net` is idempotent on legacy boards

`add_net` now returns an existing legacy net's observed numeric ID without
writing when the requested name is already declared. Its JSON response adds a
`created` boolean so callers can distinguish a new insertion from an idempotent
no-op. New declarations use the board's newline convention, canonical tab
indentation, escaped S-expression text, and an ID one greater than the highest
observed top-level declaration.

KiCad 10 boards still refuse the operation before writing because they have no
top-level numeric net table. That refusal is now the structured
`unsupported_capability` kind. Create a KiCad 10 net by naming it on a pad or
copper item instead.

## Unreleased: `score_placement` discloses whether it scored a live or saved board (patch release)

`score_placement` always read the saved `.kicad_pcb` file, even when KiCad held
that exact board open live with unsaved moves or edits. A hard courtyard-overlap
introduced by a live `move_component` could be entirely absent from the response
with no error and no indication the answer was stale (#595).

The tool now prefers the exact board's live IPC snapshot (via `SaveDocumentToString`,
the same read-only mechanism `run_drc`'s `sync_live_board` uses) when KiCad has it
open, falling back to the saved file otherwise. Scoring policy and every existing
field are unchanged; the response adds `source`, either `"ipc"` or `"saved_file"`
(matching `run_drc`'s own source-disclosure convention), so a caller can tell
which board state was judged.
