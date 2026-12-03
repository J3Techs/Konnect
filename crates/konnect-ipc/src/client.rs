//! KiCad 10 IPC API client using NNG + Protocol Buffers.
//!
//! KiCad 10 exposes an IPC API over NNG (nanomsg-next-gen) using protobuf messages.
//! The transport is NNG req/rep over IPC (Unix sockets / Windows named pipes).
//!
//! Socket path: set by KICAD_API_SOCKET env var when KiCAD launches a plugin,
//! or can be manually specified.
//!
//! Protocol: ApiRequest envelope containing a google.protobuf.Any body → ApiResponse.

use crate::gen::kiapi;
use crate::types::*;
use anyhow::{Context, Result};
// NNG SetOpt trait is brought in scope automatically by the nng crate's prelude
use prost::Message;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use tracing::{debug, warn};

/// How long the per-layer name lookups behind `get_enabled_layers_with_names_in`
/// may wait on KiCad in total. One socket and one round trip each, and up to
/// 32 enabled layers: at the default receive timeout, a KiCad that wedges
/// mid-loop would hold a read for a quarter of an hour. The names are
/// cosmetic, so the budget stops the loop and the canonical names stand.
///
/// The budget is a wall-clock bound on the waiting, not just on when the last
/// lookup may start: each lookup is sent with whatever is left of it as its own
/// receive timeout, so the one that runs out of budget gives up at the deadline
/// instead of falling back on [`COMMAND_RECV_TIMEOUT`].
const LAYER_NAME_BUDGET: std::time::Duration = std::time::Duration::from_secs(10);

/// How long a command waits for KiCad's reply when the caller has no deadline
/// of its own. Long enough for slow board operations like a zone refill.
const COMMAND_RECV_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(30);

/// How long a command waits to hand its request to the transport. The socket
/// is already dialed by then, so this only bounds a send queue that will not
/// drain.
const COMMAND_SEND_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(5);

/// Converts KiCAD nanometers to millimeters.
fn nm_to_mm(nm: i64) -> f64 {
    nm as f64 / 1_000_000.0
}

fn pad_type_name(value: i32) -> Option<String> {
    use kiapi::board::types::PadType;
    match PadType::try_from(value).ok()? {
        PadType::PtPth => Some("thru_hole".to_string()),
        PadType::PtSmd => Some("smd".to_string()),
        PadType::PtEdgeConnector => Some("edge_connector".to_string()),
        PadType::PtNpth => Some("np_thru_hole".to_string()),
        PadType::PtUnknown => None,
    }
}

fn pad_shape_name(value: i32) -> Option<String> {
    use kiapi::board::types::PadStackShape;
    match PadStackShape::try_from(value).ok()? {
        PadStackShape::PssCircle => Some("circle".to_string()),
        PadStackShape::PssRectangle => Some("rect".to_string()),
        PadStackShape::PssOval => Some("oval".to_string()),
        PadStackShape::PssTrapezoid => Some("trapezoid".to_string()),
        PadStackShape::PssRoundrect => Some("roundrect".to_string()),
        PadStackShape::PssChamferedrect => Some("chamfered_rect".to_string()),
        PadStackShape::PssCustom => Some("custom".to_string()),
        PadStackShape::PssUnknown => None,
    }
}

fn drill_shape_name(value: i32) -> Option<String> {
    use kiapi::board::types::DrillShape;
    match DrillShape::try_from(value).ok()? {
        DrillShape::DsCircle => Some("circle".to_string()),
        DrillShape::DsOblong => Some("oval".to_string()),
        DrillShape::DsUndefined | DrillShape::DsUnknown => None,
    }
}

fn optional_point_in_mm(point: Option<kiapi::common::types::Vector2>) -> Option<IpcVector2> {
    point.map(point_in_mm)
}

struct PadGeometry {
    rotation_deg: Option<f64>,
    shape: Option<String>,
    size: Option<IpcVector2>,
    drill: Option<IpcPadDrill>,
    copper_layers: Vec<IpcPadLayerGeometry>,
    corner_rounding_ratio: Option<f64>,
    zone_connection: Option<IpcPadZoneConnection>,
    thermal: Option<IpcPadThermal>,
}

fn pad_geometry(pad: &kiapi::board::types::Pad) -> PadGeometry {
    let Some(stack) = pad.pad_stack.as_ref() else {
        return PadGeometry {
            rotation_deg: None,
            shape: None,
            size: None,
            drill: None,
            copper_layers: Vec::new(),
            corner_rounding_ratio: None,
            zone_connection: None,
            thermal: None,
        };
    };
    let copper_layers: Vec<_> = stack
        .copper_layers
        .iter()
        .map(|layer| {
            let custom = layer.shape == kiapi::board::types::PadStackShape::PssCustom as i32;
            let primitives = custom.then(|| {
                layer
                    .custom_shapes
                    .iter()
                    .enumerate()
                    .map(|(index, shape)| {
                        crate::builders::pad_primitive_from_proto(shape)
                            .map_err(|error| format!("primitive {index}: {error}"))
                    })
                    .collect::<std::result::Result<Vec<_>, String>>()
            });
            let (custom_primitives, custom_primitives_unreadable) = match primitives {
                Some(Ok(primitives)) => (Some(primitives), None),
                Some(Err(reason)) => (None, Some(reason)),
                None => (None, None),
            };
            IpcPadLayerGeometry {
                layer: layer_enum_to_name(layer.layer).to_string(),
                shape: pad_shape_name(layer.shape),
                size: optional_point_in_mm(layer.size),
                offset: optional_point_in_mm(layer.offset),
                corner_rounding_ratio: (layer.corner_rounding_ratio != 0.0)
                    .then_some(layer.corner_rounding_ratio),
                chamfer_ratio: (layer.chamfer_ratio != 0.0).then_some(layer.chamfer_ratio),
                custom_anchor_shape: custom
                    .then(|| pad_shape_name(layer.custom_anchor_shape))
                    .flatten(),
                custom_primitives,
                custom_primitives_unreadable,
            }
        })
        .collect();
    let shape = copper_layers.first().and_then(|layer| layer.shape.clone());
    let size = copper_layers.first().and_then(|layer| layer.size.clone());
    let drill = stack.drill.as_ref().map(|drill| IpcPadDrill {
        shape: drill_shape_name(drill.shape),
        size: optional_point_in_mm(drill.diameter),
        start_layer: (drill.start_layer != 0)
            .then(|| layer_enum_to_name(drill.start_layer).to_string()),
        end_layer: (drill.end_layer != 0).then(|| layer_enum_to_name(drill.end_layer).to_string()),
    });
    let corner_rounding_ratio = copper_layers
        .first()
        .and_then(|layer| layer.corner_rounding_ratio);
    PadGeometry {
        rotation_deg: stack.angle.as_ref().map(|angle| angle.value_degrees),
        shape,
        size,
        drill,
        copper_layers,
        corner_rounding_ratio,
        zone_connection: stack
            .zone_settings
            .as_ref()
            .and_then(|settings| IpcPadZoneConnection::from_proto(settings.zone_connection)),
        thermal: stack
            .zone_settings
            .as_ref()
            .and_then(|settings| settings.thermal_spokes.as_ref())
            .map(IpcPadThermal::from_proto),
    }
}

/// Map a BoardLayer enum integer back to a KiCAD layer name string.
fn layer_enum_to_name(layer: i32) -> &'static str {
    kiapi::board::types::BoardLayer::try_from(layer)
        .ok()
        .and_then(crate::builders::layer_name)
        .unwrap_or("Unknown")
}

/// A placed footprint's anchor in board nanometres, and its orientation in
/// degrees.
///
/// KiCad keeps a footprint's children in absolute board coordinates, so this
/// is the frame that turns them back into the footprint-local numbers a
/// `.kicad_mod` shows, and back again.
fn footprint_frame(fp: &kiapi::board::types::FootprintInstance) -> ((i64, i64), f64) {
    let pos = fp.position.unwrap_or_default();
    let angle = fp
        .orientation
        .as_ref()
        .map(|a| a.value_degrees)
        .unwrap_or(0.0);
    ((pos.x_nm, pos.y_nm), angle)
}

/// The shape family of a graphic geometry, named as the tool schemas name it.
fn geometry_kind(geometry: &kiapi::common::types::graphic_shape::Geometry) -> &'static str {
    use kiapi::common::types::graphic_shape::Geometry;
    match geometry {
        Geometry::Segment(_) => "segment",
        Geometry::Rectangle(_) => "rectangle",
        Geometry::Arc(_) => "arc",
        Geometry::Circle(_) => "circle",
        Geometry::Polygon(_) => "polygon",
        Geometry::Bezier(_) => "bezier",
    }
}

/// How many outlines a polygon's `PolySet` carries and how many holes across
/// them. `(0, 0)` for any other geometry.
///
/// `geometry_points` reports the first outline only, and the edit path rebuilds
/// the shape from a single outline — so a footprint carrying a cutout would read
/// back looking correct and be flattened on the next write. Counting them is
/// what lets both ends say so.
fn polygon_extent(geometry: &kiapi::common::types::graphic_shape::Geometry) -> (usize, usize) {
    use kiapi::common::types::graphic_shape::Geometry;
    match geometry {
        Geometry::Polygon(ps) => (
            ps.polygons.len(),
            ps.polygons.iter().map(|p| p.holes.len()).sum(),
        ),
        _ => (0, 0),
    }
}

/// Refuse or rewrite `shape`'s outline, returning the kind it was.
///
/// Split out of [`KiCadIpcClient::set_footprint_graphic_points`] so the refusals
/// can be tested. They previously sat inside the loop that walks a live
/// footprint's items, so reaching any of them needed a running KiCad — which
/// meant the only guarantee that a bad request writes nothing was that nobody
/// had tried it. That is the shape #117 shipped in: an outbound message that
/// encodes cleanly and is semantically wrong.
///
/// Every refusal happens before any mutation, so a caller that gets an `Err`
/// here has an untouched shape and the caller sends no `UpdateItems`.
fn replace_polygon_outline(
    shape: &mut kiapi::board::types::BoardGraphicShape,
    reference: &str,
    uuid: &str,
    points_mm: &[(f64, f64)],
    anchor: (i64, i64),
    to_board: &crate::transform::Xform,
) -> Result<&'static str> {
    let kind = shape
        .shape
        .as_ref()
        .and_then(|s| s.geometry.as_ref())
        .map(geometry_kind)
        .unwrap_or("unknown");
    if kind != "polygon" {
        anyhow::bail!(
            "graphic '{}' on '{}' is a {}; only polygons take a vertex list",
            uuid,
            reference,
            kind
        );
    }
    if points_mm.len() < 3 {
        anyhow::bail!("a polygon needs at least 3 points, got {}", points_mm.len());
    }
    // The rebuild below emits one outline with no holes. Rejecting a shape that
    // carries more is the difference between refusing the edit and silently
    // deleting a cutout the caller never mentioned.
    let (outlines, holes) = shape
        .shape
        .as_ref()
        .and_then(|s| s.geometry.as_ref())
        .map(polygon_extent)
        .unwrap_or((0, 0));
    if outlines > 1 || holes > 0 {
        anyhow::bail!(
            "polygon '{}' on '{}' carries {} outline(s) and {} hole(s); this tool \
             replaces a single outline and would discard the rest, so it will not \
             write it — edit this one in KiCad",
            uuid,
            reference,
            outlines,
            holes
        );
    }

    let nodes = points_mm
        .iter()
        .map(|&(x, y)| {
            let (rx, ry) =
                to_board.point(crate::builders::mm_to_nm(x), crate::builders::mm_to_nm(y));
            kiapi::common::types::PolyLineNode {
                geometry: Some(kiapi::common::types::poly_line_node::Geometry::Point(
                    kiapi::common::types::Vector2 {
                        x_nm: anchor.0 + rx,
                        y_nm: anchor.1 + ry,
                    },
                )),
            }
        })
        .collect();

    if let Some(s) = shape.shape.as_mut() {
        s.geometry = Some(kiapi::common::types::graphic_shape::Geometry::Polygon(
            kiapi::common::types::PolySet {
                polygons: vec![kiapi::common::types::PolygonWithHoles {
                    outline: Some(kiapi::common::types::PolyLine {
                        nodes,
                        closed: true,
                    }),
                    holes: vec![],
                }],
            },
        ));
    }
    Ok(kind)
}

/// Refuse or rewrite `shape`'s defining points, returning the kind it was: a
/// polygon's outline (see [`replace_polygon_outline`]), a segment's start and
/// end, an arc's start, mid and end, or a circle's centre and radius point.
/// A rectangle is refused: in a rotated footprint its two corners do not
/// survive the turn into board coordinates as a rectangle. Every refusal
/// happens before any mutation.
fn replace_shape_points(
    shape: &mut kiapi::board::types::BoardGraphicShape,
    reference: &str,
    uuid: &str,
    points_mm: &[(f64, f64)],
    anchor: (i64, i64),
    to_board: &crate::transform::Xform,
) -> Result<&'static str> {
    use kiapi::common::types::graphic_shape::Geometry;
    let kind = shape
        .shape
        .as_ref()
        .and_then(|s| s.geometry.as_ref())
        .map(geometry_kind)
        .unwrap_or("unknown");
    let want = match kind {
        "polygon" => {
            return replace_polygon_outline(shape, reference, uuid, points_mm, anchor, to_board)
        }
        "segment" | "circle" => 2,
        "arc" => 3,
        other => anyhow::bail!(
            "graphic '{uuid}' on '{reference}' is a {other}; a live board edits polygons, \
             segments, arcs and circles — save and close the board to edit it in the saved file"
        ),
    };
    if points_mm.len() != want {
        anyhow::bail!(
            "a {kind} takes exactly {want} points, got {}",
            points_mm.len()
        );
    }
    let board: Vec<kiapi::common::types::Vector2> = points_mm
        .iter()
        .map(|&(x, y)| {
            let (rx, ry) =
                to_board.point(crate::builders::mm_to_nm(x), crate::builders::mm_to_nm(y));
            kiapi::common::types::Vector2 {
                x_nm: anchor.0 + rx,
                y_nm: anchor.1 + ry,
            }
        })
        .collect();
    if board.windows(2).any(|pair| pair[0] == pair[1]) || (want == 3 && board[0] == board[2]) {
        anyhow::bail!("a {kind}'s points must be distinct");
    }
    match shape.shape.as_mut().and_then(|s| s.geometry.as_mut()) {
        Some(Geometry::Segment(segment)) => {
            segment.start = Some(board[0]);
            segment.end = Some(board[1]);
        }
        Some(Geometry::Circle(circle)) => {
            circle.center = Some(board[0]);
            circle.radius_point = Some(board[1]);
        }
        Some(Geometry::Arc(arc)) => {
            arc.start = Some(board[0]);
            arc.mid = Some(board[1]);
            arc.end = Some(board[2]);
        }
        _ => unreachable!("the kind was matched above"),
    }
    Ok(kind)
}

/// The defining vertices of a graphic geometry, in absolute board nanometres.
fn geometry_points(geometry: &kiapi::common::types::graphic_shape::Geometry) -> Vec<(i64, i64)> {
    use kiapi::common::types::graphic_shape::Geometry;
    // An absent vertex yields nothing rather than the origin. Substituting
    // (0, 0) would report a shape that looks well-formed and is silently in the
    // wrong place; a short list is visibly wrong at the point of use.
    let pt = |v: &Option<kiapi::common::types::Vector2>| v.map(|p| (p.x_nm, p.y_nm));
    let pts = |vs: [&Option<kiapi::common::types::Vector2>; 4], n: usize| {
        vs[..n].iter().filter_map(|v| pt(v)).collect::<Vec<_>>()
    };
    let none = &None;
    match geometry {
        Geometry::Segment(s) => pts([&s.start, &s.end, none, none], 2),
        Geometry::Rectangle(r) => pts([&r.top_left, &r.bottom_right, none, none], 2),
        Geometry::Arc(a) => pts([&a.start, &a.mid, &a.end, none], 3),
        Geometry::Circle(c) => pts([&c.center, &c.radius_point, none, none], 2),
        Geometry::Bezier(b) => pts([&b.start, &b.control1, &b.control2, &b.end], 4),
        Geometry::Polygon(ps) => ps
            .polygons
            .first()
            .and_then(|p| p.outline.as_ref())
            .map(|o| {
                o.nodes
                    .iter()
                    .filter_map(|n| match n.geometry.as_ref() {
                        Some(kiapi::common::types::poly_line_node::Geometry::Point(p)) => {
                            Some((p.x_nm, p.y_nm))
                        }
                        _ => None,
                    })
                    .collect()
            })
            .unwrap_or_default(),
    }
}

/// Wrap a protobuf message into a prost_types::Any with the correct type_url.
fn pack_any<M: Message>(msg: &M, type_name: &str) -> prost_types::Any {
    let mut buf = Vec::new();
    msg.encode(&mut buf).expect("protobuf encode failed");
    prost_types::Any {
        type_url: format!("type.googleapis.com/{}", type_name),
        value: buf,
    }
}

/// Decode a prost_types::Any into a specific protobuf message type.
fn unpack_any<M: Message + Default>(any: &prost_types::Any) -> Result<M> {
    M::decode(any.value.as_slice()).context("Failed to decode protobuf Any body")
}

/// A `BoardStackup` as the crate's own types.
///
/// Field for field what KiCad 10.0.6's `BOARD_STACKUP::Serialize` fills: a
/// copper layer's material is always "copper"; a dielectric's materials, εr and
/// loss tangents are per sub-layer; a solder mask carries its own εr and loss
/// tangent; a color is present only when the board specifies one.
///
/// KiCad 10.0.4 fills less: no finish, impedance or edge message, no layer
/// `enabled` flag, no dielectric type, and an empty dielectric detail (its
/// sub-layers go to a detached message). What it did not send stays `None` or
/// empty here rather than reading as a protobuf default.
fn stackup_from_proto(stackup: &kiapi::board::BoardStackup) -> IpcBoardStackup {
    use kiapi::board::board_stackup_layer::Details;
    use kiapi::board::{BoardEdgeConnectorType, BoardStackupDielectricType, BoardStackupLayerType};

    let nm = |d: &Option<kiapi::common::types::Distance>| d.as_ref().map_or(0, |d| d.value_nm);
    let hex = |c: &kiapi::common::types::Color| {
        let byte = |v: f64| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
        format!(
            "#{:02X}{:02X}{:02X}{:02X}",
            byte(c.r),
            byte(c.g),
            byte(c.b),
            byte(c.a)
        )
    };
    // A proto3 bool has no presence. 10.0.6 sets `enabled` alongside the
    // board settings it added; 10.0.4 sets neither, so its all-false layers
    // are no evidence of disabled layers.
    let enabled_reported = stackup.finish.is_some()
        || stackup.impedance.is_some()
        || stackup.edge.is_some()
        || stackup.layers.iter().any(|layer| layer.enabled);

    let layers = stackup
        .layers
        .iter()
        .map(|layer| {
            let kind = match BoardStackupLayerType::try_from(layer.r#type) {
                Ok(BoardStackupLayerType::BsltCopper) => "copper",
                Ok(BoardStackupLayerType::BsltDielectric) => "dielectric",
                Ok(BoardStackupLayerType::BsltSoldermask) => "soldermask",
                Ok(BoardStackupLayerType::BsltSilkscreen) => "silkscreen",
                Ok(BoardStackupLayerType::BsltSolderpaste) => "solderpaste",
                _ => "undefined",
            };
            // A dielectric has no board layer; KiCad sends BL_UNDEFINED for it.
            let board_layer = kiapi::board::types::BoardLayer::try_from(layer.layer)
                .ok()
                .and_then(crate::builders::layer_name)
                .map(str::to_string);
            let mut out = IpcStackupLayer {
                layer: board_layer,
                user_name: Some(layer.user_name.clone()).filter(|n| !n.is_empty()),
                kind: kind.to_string(),
                enabled: enabled_reported.then_some(layer.enabled),
                thickness_nm: nm(&layer.thickness),
                material: layer.material_name.clone(),
                color: layer.color.as_ref().map(hex),
                dielectric_type: None,
                dielectric: Vec::new(),
                epsilon_r: None,
                loss_tangent: None,
            };
            match &layer.details {
                Some(Details::Dielectric(dielectric)) => {
                    out.dielectric_type =
                        match BoardStackupDielectricType::try_from(dielectric.r#type) {
                            // The proto default: KiCad set no type.
                            Ok(BoardStackupDielectricType::BsdtUnknown) => None,
                            Ok(BoardStackupDielectricType::BsdtCore) => Some("core"),
                            Ok(BoardStackupDielectricType::BsdtPrepreg) => Some("prepreg"),
                            Ok(BoardStackupDielectricType::BsdtNone) => Some("none"),
                            Err(_) => Some("unknown"),
                        }
                        .map(str::to_string);
                    out.dielectric = dielectric
                        .layer
                        .iter()
                        .map(|sub| IpcStackupDielectric {
                            thickness_nm: nm(&sub.thickness),
                            material: sub.material_name.clone(),
                            epsilon_r: sub.epsilon_r,
                            loss_tangent: sub.loss_tangent,
                            thickness_locked: sub.thickness_locked,
                        })
                        .collect();
                }
                Some(Details::Soldermask(mask)) => {
                    out.material = mask.material_name.clone();
                    out.epsilon_r = Some(mask.epsilon_r);
                    out.loss_tangent = Some(mask.loss_tangent);
                    out.thickness_nm = nm(&mask.thickness);
                }
                Some(Details::Silkscreen(silk)) => out.material = silk.material_name.clone(),
                None => {}
            }
            out
        })
        .collect();

    let edge = stackup.edge.as_ref();
    IpcBoardStackup {
        finish: stackup.finish.as_ref().map(|f| f.type_name.clone()),
        impedance_controlled: stackup.impedance.as_ref().map(|i| i.is_controlled),
        edge_connector: edge
            .and_then(|e| e.connector.as_ref())
            .map(|c| match BoardEdgeConnectorType::try_from(c.r#type) {
                Ok(BoardEdgeConnectorType::BectNone) => "none",
                Ok(BoardEdgeConnectorType::BectPlain) => "plain",
                Ok(BoardEdgeConnectorType::BectBeveled) => "beveled",
                _ => "unknown",
            })
            .map(str::to_string),
        has_edge_plating: edge
            .and_then(|e| e.plating.as_ref())
            .map(|p| p.has_edge_plating),
        layers,
    }
}

/// Decode an item only when it carries `type_name`. protobuf decoding is
/// lenient — a `BoardText` body decodes as a `BoardGraphicShape` without
/// error, yielding an item with no geometry and an empty UUID — so the
/// type_url is what says which message this is.
fn decode_as<M: Message + Default>(item: &prost_types::Any, type_name: &str) -> Option<M> {
    if !item.type_url.ends_with(type_name) {
        return None;
    }
    M::decode(item.value.as_slice()).ok()
}

/// A KIID's textual value, or `""` when KiCad sent an item without one.
fn kiid_value(id: Option<kiapi::common::types::Kiid>) -> String {
    id.map(|id| id.value).unwrap_or_default()
}

fn point_in_mm(point: kiapi::common::types::Vector2) -> IpcVector2 {
    IpcVector2 {
        x: nm_to_mm(point.x_nm),
        y: nm_to_mm(point.y_nm),
    }
}

/// The normalized kind name and first defining point of a graphic shape.
fn shape_kind_and_origin(
    shape: Option<&kiapi::common::types::GraphicShape>,
) -> (&'static str, Option<IpcVector2>) {
    use kiapi::common::types::graphic_shape::Geometry;
    use kiapi::common::types::poly_line_node::Geometry as NodeGeometry;

    let Some(geometry) = shape.and_then(|s| s.geometry.as_ref()) else {
        return ("shape", None);
    };
    match geometry {
        Geometry::Segment(segment) => ("line", segment.start.map(point_in_mm)),
        Geometry::Rectangle(rectangle) => ("rect", rectangle.top_left.map(point_in_mm)),
        Geometry::Arc(arc) => ("arc", arc.start.map(point_in_mm)),
        Geometry::Circle(circle) => ("circle", circle.center.map(point_in_mm)),
        Geometry::Polygon(polygon) => (
            "poly",
            polygon
                .polygons
                .first()
                .and_then(|p| p.outline.as_ref())
                .and_then(|outline| outline.nodes.first())
                .and_then(|node| match node.geometry.as_ref() {
                    Some(NodeGeometry::Point(point)) => Some(point_in_mm(*point)),
                    Some(NodeGeometry::Arc(arc)) => arc.start.map(point_in_mm),
                    None => None,
                }),
        ),
        Geometry::Bezier(bezier) => ("curve", bezier.start.map(point_in_mm)),
    }
}

fn unpack_required<M: Message + Default>(
    response: Option<prost_types::Any>,
    command_name: &str,
) -> Result<M> {
    let response =
        response.with_context(|| format!("KiCad returned no {command_name} response payload"))?;
    unpack_any(&response)
}

fn ensure_item_request_ok(status: i32, operation: &str) -> Result<()> {
    let status = kiapi::common::types::ItemRequestStatus::try_from(status)
        .unwrap_or(kiapi::common::types::ItemRequestStatus::IrsUnknown);
    if status != kiapi::common::types::ItemRequestStatus::IrsOk {
        anyhow::bail!(
            "KiCad {operation} request failed with {}",
            status.as_str_name()
        );
    }
    Ok(())
}

/// Marker error carried (via anyhow's error chain) by every failure where no
/// request completed a round-trip with a live KiCad: no socket path
/// configured, or the NNG dial/send failed.
///
/// Callers must classify with [`IpcFailure::from_error`], never by matching
/// error text. Why the request never arrived is read with
/// [`unreachable_reason`]; the marker itself stays a constructible unit
/// struct, so code that builds one keeps compiling and keeps classifying as
/// unreachable.
#[derive(Debug)]
pub struct TransportUnreachable;

/// The context layer that states an unreachable failure's message and records
/// its classified reason, placed directly above [`TransportUnreachable`].
///
/// Its `Display` is the message alone, so an error chain renders exactly as it
/// did when the context was a plain string.
#[derive(Debug)]
struct UnreachableDetail {
    reason: UnreachableReason,
    message: String,
}

impl std::fmt::Display for UnreachableDetail {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.message)
    }
}

/// The error for a request that never reached KiCad, carrying `reason`.
fn unreachable_error(reason: UnreachableReason, message: impl Into<String>) -> anyhow::Error {
    anyhow::Error::new(TransportUnreachable).context(UnreachableDetail {
        reason,
        message: message.into(),
    })
}

/// Why a request never reached KiCad.
///
/// Every variant needs a different fix, which is why they are kept apart:
/// before #532 each of them surfaced only as `ipc_responsive: false`, and a
/// user whose KiCad was listening could not tell that from one that was not.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnreachableReason {
    /// No endpoint address was configured or discovered.
    NotConfigured,
    /// Nothing is listening at the address: KiCad is closed, its API is
    /// disabled, or the address was left behind by a closed session.
    NoListener,
    /// The operating system refused this account access to the endpoint.
    /// That proves an authorization refusal, not who owns the endpoint. The
    /// likely causes are an endpoint created by a different account — KiCad as
    /// the desktop user while a sandboxed client runs Konnect as another — or
    /// a restrictive ACL.
    AccessDenied,
    /// A listener accepted the connection but did not complete NNG's
    /// handshake: it closed the connection, sent something that is not NNG,
    /// or stayed silent past NNG's 10-second negotiation limit. Whatever holds
    /// the address is probably not KiCad's API server (#531).
    HandshakeFailed,
    /// Any other dial or send failure.
    TransportError,
}

impl UnreachableReason {
    /// Classify the error NNG returned from a synchronous dial.
    ///
    /// Measured on Windows against named pipes: no pipe gives
    /// `ConnectionRefused`, a pipe whose security descriptor grants this
    /// account only read access gives `PermissionDenied`, a listener that
    /// closes gives `Closed`, and one that never negotiates gives `TimedOut`
    /// after 10 s. NNG's POSIX dialer maps `ENOENT` to `ECONNREFUSED` and
    /// `EACCES` to `EPERM`, so Unix sockets land on the same variants.
    pub fn from_dial_error(error: nng::Error) -> Self {
        match error {
            nng::Error::ConnectionRefused | nng::Error::EntryNotFound => Self::NoListener,
            nng::Error::PermissionDenied => Self::AccessDenied,
            nng::Error::TimedOut
            | nng::Error::Closed
            | nng::Error::ConnectionShutdown
            | nng::Error::ConnectionReset
            | nng::Error::ConnectionAborted
            | nng::Error::Protocol => Self::HandshakeFailed,
            _ => Self::TransportError,
        }
    }

    /// The stable machine-readable name reported in tool responses.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::NotConfigured => "not_configured",
            Self::NoListener => "no_listener",
            Self::AccessDenied => "access_denied",
            Self::HandshakeFailed => "handshake_failed",
            Self::TransportError => "transport_error",
        }
    }

    /// What the failure means for the user.
    pub fn explanation(self) -> &'static str {
        match self {
            Self::NotConfigured => "No KiCad IPC address is configured.",
            Self::NoListener => {
                "Nothing is listening there: KiCad may be closed, its API disabled \
                 (Edit > Preferences > Plugins > 'Enable KiCad API'), or this address left \
                 behind by a closed session."
            }
            Self::AccessDenied => {
                "The operating system refused this account access to the endpoint. Likely \
                 causes: the endpoint was created by a different account, as when a sandboxed \
                 AI client (for example Codex on Windows) runs Konnect as a separate user, or \
                 a restrictive ACL. Known workaround: run Konnect as the same operating-system \
                 user as KiCad, outside the sandbox."
            }
            Self::HandshakeFailed => {
                "A listener accepted the connection but did not complete NNG's handshake, so \
                 it is probably not KiCad's API server; another program may hold this address."
            }
            Self::TransportError => "The connection failed before a request reached KiCad.",
        }
    }
}

impl std::fmt::Display for TransportUnreachable {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "KiCad IPC transport unreachable")
    }
}

impl std::error::Error for TransportUnreachable {}

/// Whether `error` came from a request that never reached KiCad.
///
/// The borrowing form of [`IpcFailure::from_error`], for callers that only
/// need the classification (logging a fallback) and must leave the error
/// intact. Like `from_error`, it walks the chain — never the message text.
pub fn is_transport_unreachable(error: &anyhow::Error) -> bool {
    error
        .chain()
        .any(|cause| cause.is::<TransportUnreachable>())
}

/// Why `error` never reached KiCad, or `None` when it did (or may have).
///
/// Classifies by type, never by message text: the [`TransportUnreachable`]
/// marker decides whether the request was unreachable, and the reason comes
/// from the detail layer above it. anyhow's `downcast_ref` searches every
/// context layer, so context a caller adds later does not hide it. A marker
/// built without that layer is an unclassified [`UnreachableReason::TransportError`].
pub fn unreachable_reason(error: &anyhow::Error) -> Option<UnreachableReason> {
    if !is_transport_unreachable(error) {
        return None;
    }
    Some(
        error
            .downcast_ref::<UnreachableDetail>()
            .map_or(UnreachableReason::TransportError, |detail| detail.reason),
    )
}

/// What one bounded `Ping` established about the configured endpoint.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PingOutcome {
    /// KiCad answered the Ping with `AS_OK`.
    Responsive,
    /// The request never reached KiCad; `reason` says why.
    Unreachable {
        reason: UnreachableReason,
        message: String,
    },
    /// The request did not complete and may have reached the endpoint. An
    /// explicit KiCad error status (for example `AS_NOT_READY` while an editor
    /// is still starting) proves receipt; a receive timeout, a malformed
    /// reply, or a reply without a status does not. `message` carries KiCad's
    /// status text when there was one.
    RequestFailed { message: String },
}

impl PingOutcome {
    pub fn is_responsive(&self) -> bool {
        matches!(self, Self::Responsive)
    }

    /// The machine-readable failure kind, or `None` when the Ping succeeded
    /// with `AS_OK`. An error status from KiCad is `request_failed`, not `None`.
    pub fn failure_kind(&self) -> Option<&'static str> {
        match self {
            Self::Responsive => None,
            Self::Unreachable { reason, .. } => Some(reason.as_str()),
            Self::RequestFailed { .. } => Some("request_failed"),
        }
    }

    /// The full diagnostic for a failure, or `None` when the Ping succeeded
    /// with `AS_OK`.
    pub fn failure_message(&self) -> Option<&str> {
        match self {
            Self::Responsive => None,
            Self::Unreachable { message, .. } | Self::RequestFailed { message } => Some(message),
        }
    }
}

/// What `GetItems` said about one class of board items.
enum Listed {
    Items(Vec<prost_types::Any>),
    /// KiCad declined to list the class at all.
    Refused(UnavailableReason),
}

/// Typed KiCad response status for a request that completed a round trip.
///
/// Keeping the numeric status in the error chain lets capability discovery
/// distinguish an unsupported/unhandled command from an unreachable editor
/// without matching human-readable error text.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ApiStatusError {
    pub code: i32,
    pub code_name: String,
    pub message: String,
}

impl ApiStatusError {
    pub fn from_error(error: &anyhow::Error) -> Option<&Self> {
        error.chain().find_map(|cause| cause.downcast_ref::<Self>())
    }

    pub fn is_unsupported(&self) -> bool {
        self.code == kiapi::common::ApiStatusCode::AsUnhandled as i32
            || self.code == kiapi::common::ApiStatusCode::AsUnimplemented as i32
    }

    /// KiCad refused the request with AS_BUSY, before handling it.
    pub fn is_busy(&self) -> bool {
        self.code == kiapi::common::ApiStatusCode::AsBusy as i32
    }
}

/// Run `request` again while KiCad refuses it with AS_BUSY, until `timeout`.
///
/// KiCad answers AS_BUSY before it handles a request, so sending it again
/// never repeats work KiCad did. Any other error ends the wait at once.
/// KiCad 10 keeps answering reads (open documents, items) during a zone
/// fill and refuses only edits and saves, so a read is no readiness probe:
/// retry the request that needs the editor instead.
pub fn retry_while_busy<T>(
    timeout: std::time::Duration,
    mut request: impl FnMut() -> Result<T>,
) -> Result<T> {
    let deadline = std::time::Instant::now() + timeout;
    let mut pause = std::time::Duration::from_millis(50);
    loop {
        match request() {
            Ok(value) => return Ok(value),
            Err(error) => {
                let busy = ApiStatusError::from_error(&error).is_some_and(ApiStatusError::is_busy);
                let now = std::time::Instant::now();
                if !busy || now >= deadline {
                    return Err(error);
                }
                std::thread::sleep(pause.min(deadline - now));
                pause = (pause * 2).min(std::time::Duration::from_secs(1));
            }
        }
    }
}

impl std::fmt::Display for ApiStatusError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            formatter,
            "KiCad IPC error: {} ({})",
            self.message, self.code_name
        )
    }
}

impl std::error::Error for ApiStatusError {}

/// A live document reply did not carry the identity required by its requested
/// editor kind.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IpcDocumentObservationError {
    pub editor: IpcEditorKind,
    pub reason: String,
}

impl std::fmt::Display for IpcDocumentObservationError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            formatter,
            "KiCad returned a malformed {} document identity: {}",
            self.editor.as_str(),
            self.reason
        )
    }
}

impl std::error::Error for IpcDocumentObservationError {}

/// A board-bearing operation could not resolve one exact live KiCad document.
///
/// `NoOpenDocuments` and `WrongDocument` positively prove that the requested
/// board is not open and may therefore permit the guarded file fallback.
/// `AmbiguousDocument` and `StaleDocument` do not prove absence and must fail
/// closed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BoardTargetError {
    NoOpenDocuments {
        requested: String,
    },
    WrongDocument {
        requested: String,
        open_documents: Vec<String>,
    },
    AmbiguousDocument {
        requested: String,
        candidates: Vec<String>,
    },
    UnresolvedDocumentIdentities {
        requested: String,
        reasons: Vec<String>,
    },
    StaleDocument {
        requested: String,
        previously_bound: String,
        open_documents: Vec<String>,
    },
}

/// A reference designator did not identify one exact placed footprint.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FootprintTargetError {
    Missing { reference: String },
    Ambiguous { reference: String, matches: usize },
}

impl std::fmt::Display for FootprintTargetError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Missing { reference } => write!(formatter, "Footprint '{reference}' not found"),
            Self::Ambiguous { reference, matches } => write!(
                formatter,
                "Footprint reference '{reference}' is ambiguous: KiCad returned {matches} matches"
            ),
        }
    }
}

impl std::error::Error for FootprintTargetError {}

impl BoardTargetError {
    pub fn proves_not_open(&self) -> bool {
        matches!(
            self,
            Self::NoOpenDocuments { .. } | Self::WrongDocument { .. }
        )
    }
}

impl std::fmt::Display for BoardTargetError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoOpenDocuments { requested } => write!(
                formatter,
                "requested board '{requested}' is not open because KiCad reports no PCB documents"
            ),
            Self::WrongDocument {
                requested,
                open_documents,
            } => write!(
                formatter,
                "requested board '{requested}' is not open in KiCad (open boards: {})",
                open_documents.join(", ")
            ),
            Self::AmbiguousDocument {
                requested,
                candidates,
            } => write!(
                formatter,
                "requested board '{requested}' cannot be resolved uniquely ({})",
                candidates.join("; ")
            ),
            Self::UnresolvedDocumentIdentities { requested, reasons } => write!(
                formatter,
                "KiCad's open documents cannot be compared safely with requested board '{requested}' ({})",
                reasons.join("; ")
            ),
            Self::StaleDocument {
                requested,
                previously_bound,
                open_documents,
            } => write!(
                formatter,
                "requested board '{requested}' was bound to '{previously_bound}', but that document is no longer uniquely open (open boards: {})",
                open_documents.join(", ")
            ),
        }
    }
}

impl std::error::Error for BoardTargetError {}

/// Why an IPC operation failed, for callers deciding whether a file-based
/// fallback is safe.
///
/// `Unreachable` means the transport never delivered the request — IPC is
/// unconfigured (empty socket path) or the dial/send failed — so no live
/// KiCad can be holding the board, and editing the board file directly
/// cannot race an editor.
///
/// `Target` retains a typed board-identity decision. Only target errors whose
/// [`BoardTargetError::proves_not_open`] is true may permit a file fallback.
///
/// `Uncertain` means no authoritative reply established the delivered
/// request's outcome, or a transaction's rollback failed. `Rejected` covers
/// the remaining failures, including explicit API refusals.
/// KiCad is — or may be — alive on the other end, so a file edit could be
/// silently overwritten on its next save. Fail closed.
#[derive(Debug)]
pub enum IpcFailure {
    Unreachable(String),
    Rejected(String),
    /// A delivered request has no confirmed outcome. Never retry a mutation
    /// or fall back to a file write on this evidence.
    Uncertain(String),
    /// A timed-out batch was dropped and its exact live snapshot restored.
    Recovered(String),
    Target {
        error: BoardTargetError,
        message: String,
    },
}

impl IpcFailure {
    /// Classify an error from any [`KiCadIpcClient`] operation by walking its
    /// chain for the [`TransportUnreachable`] marker — never by matching
    /// message text.
    pub fn from_error(error: anyhow::Error) -> Self {
        let message = format!("{error:#}");
        if error.downcast_ref::<IpcOutcomeUnknown>().is_some() {
            IpcFailure::Uncertain(message)
        } else if error.downcast_ref::<IpcBatchRecovered>().is_some() {
            IpcFailure::Recovered(message)
        } else if let Some(target) = error
            .chain()
            .find_map(|cause| cause.downcast_ref::<BoardTargetError>().cloned())
        {
            IpcFailure::Target {
                error: target,
                message,
            }
        } else if is_transport_unreachable(&error) {
            IpcFailure::Unreachable(message)
        } else {
            IpcFailure::Rejected(message)
        }
    }

    pub fn message(&self) -> &str {
        match self {
            IpcFailure::Unreachable(message)
            | IpcFailure::Rejected(message)
            | IpcFailure::Uncertain(message)
            | IpcFailure::Recovered(message)
            | IpcFailure::Target { message, .. } => message,
        }
    }
}

/// The request was sent, but no authoritative response was obtained.
#[derive(Debug)]
pub struct IpcOutcomeUnknown {
    pub command: String,
    pub reason: String,
}

impl std::fmt::Display for IpcOutcomeUnknown {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "KiCad IPC outcome unknown for {}: {}. Do not retry the mutation until the live board has been reconciled", self.command, self.reason)
    }
}

impl std::error::Error for IpcOutcomeUnknown {}

#[derive(Debug)]
pub struct IpcBatchRecovered {
    pub commit_id: String,
}

impl std::fmt::Display for IpcBatchRecovered {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "KiCad batch {} aborted after a late reply; rollback confirmed and exact live snapshot restored", self.commit_id)
    }
}

impl std::error::Error for IpcBatchRecovered {}

#[derive(Debug)]
struct LateReply;

impl std::fmt::Display for LateReply {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("KiCad answered after the operation timeout")
    }
}

impl std::error::Error for LateReply {}

struct RecoveryWindow {
    document: kiapi::common::types::DocumentSpecifier,
    contents: String,
    receive_timeout: std::time::Duration,
    budget: std::time::Duration,
    deadline: Option<std::time::Instant>,
}

/// The wait one sent command was given for its reply, as the client set it
/// on the socket. Tests read these to check the recovery budget against the
/// client's own clock rather than against how fast the machine ran.
#[cfg(test)]
#[derive(Clone, Debug)]
struct ReceiveWait {
    command: String,
    /// When the wait began: the instant lateness and the shared deadline are
    /// both measured from.
    started: std::time::Instant,
    /// The receive timeout the socket was given for this reply.
    bound: std::time::Duration,
    /// Whether the command was sent inside a recovery batch.
    budgeted: bool,
    /// The shared recovery deadline in force when the command was sent.
    deadline: Option<std::time::Instant>,
}

impl std::fmt::Display for IpcFailure {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "{}", self.message())
    }
}

pub struct KiCadIpcClient {
    socket_path: String,
    kicad_token: String,
    client_name: String,
    bound_board: std::sync::Mutex<Option<BoundBoardTarget>>,
    recovery: Option<std::sync::Mutex<RecoveryWindow>>,
    #[cfg(test)]
    receive_waits: Option<std::sync::Arc<std::sync::Mutex<Vec<ReceiveWait>>>>,
}

#[derive(Clone)]
struct BoundBoardTarget {
    requested: PathBuf,
    document: kiapi::common::types::DocumentSpecifier,
}

impl KiCadIpcClient {
    /// Create a client connecting to the given IPC socket path.
    /// If empty, tries KICAD_API_SOCKET environment variable.
    ///
    /// This is the last-resort fallback for embedders that construct a client
    /// directly. Konnect's server resolves the address once at startup — config
    /// file, then the env var, then [`crate::socket::detect_ipc_address`] — and
    /// hands the result in, so an empty path here means that resolution already
    /// came up empty.
    pub fn new(socket_path: impl Into<String>) -> Self {
        let path = socket_path.into();
        let effective_path = if path.is_empty() {
            std::env::var("KICAD_API_SOCKET").unwrap_or_default()
        } else {
            path
        };
        KiCadIpcClient {
            socket_path: effective_path,
            kicad_token: std::env::var("KICAD_API_TOKEN").unwrap_or_default(),
            client_name: format!("konnect-{}", std::process::id()),
            bound_board: std::sync::Mutex::new(None),
            recovery: None,
            #[cfg(test)]
            receive_waits: None,
        }
    }

    /// Create a client with an explicit API token.
    ///
    /// KiCad supplies this token to executable plugins through
    /// `KICAD_API_TOKEN`. This constructor is useful for clients that obtain
    /// the connection details through another discovery mechanism.
    pub fn new_with_token(socket_path: impl Into<String>, token: impl Into<String>) -> Self {
        let mut client = Self::new(socket_path);
        client.kicad_token = token.into();
        client
    }

    /// Send a protobuf command and return the response Any.
    fn send_command(
        &self,
        command: &impl Message,
        type_name: &str,
    ) -> Result<Option<prost_types::Any>> {
        self.send_command_within(command, type_name, COMMAND_RECV_TIMEOUT)
    }

    /// As [`Self::send_command`], for a caller whose own deadline is shorter
    /// than [`COMMAND_RECV_TIMEOUT`]: `recv_timeout` is how long this one call
    /// may wait for KiCad's reply. Timing out that way is an ordinary reply
    /// failure, not a [`TransportUnreachable`] one — the caller ran out of
    /// patience, which is no evidence about the endpoint.
    fn send_command_within(
        &self,
        command: &impl Message,
        type_name: &str,
        recv_timeout: std::time::Duration,
    ) -> Result<Option<prost_types::Any>> {
        if self.socket_path.is_empty() {
            return Err(unreachable_error(
                UnreachableReason::NotConfigured,
                "KiCAD IPC socket path not configured. To fix: \
                 (1) in KiCAD, enable Edit > Preferences > Plugins > 'Enable KiCad API' \
                 and copy the listed ipc:// address; \
                 (2) paste it into the 'IPC Socket' field of the Konnect settings dialog \
                 (Tools > External Plugins > Konnect) and save; \
                 (3) restart the AI client so the server rereads settings. \
                 Alternatively set ipc_socket_path in konnect-settings.json or launch \
                 via KiCAD (which sets KICAD_API_SOCKET). \
                 Full guide: https://github.com/mixelpixx/Konnect/blob/main/docs/TROUBLESHOOTING.md",
            ));
        }

        let request = kiapi::common::ApiRequest {
            header: Some(kiapi::common::ApiRequestHeader {
                kicad_token: self.kicad_token.clone(),
                client_name: self.client_name.clone(),
            }),
            message: Some(pack_any(command, type_name)),
        };

        let request_bytes = request.encode_to_vec();
        debug!(
            "[BETA] IPC → {} ({} bytes) to {}",
            type_name,
            request_bytes.len(),
            crate::redact_endpoint(&self.socket_path)
        );

        // Connect via NNG req0 socket
        let socket =
            nng::Socket::new(nng::Protocol::Req0).context("Failed to create NNG socket")?;

        // Bound every step: a busy or wedged KiCAD must produce an error the
        // tools can surface, never an indefinite hang (the predecessor
        // project's sync/autoroute hangs blocked for >600 s on exactly this).
        // The receive bound is the caller's, so a caller on a deadline gets
        // its own answer back by then rather than this command's default.
        use nng::options::Options;
        let recovery_remaining = self.recovery_remaining()?;
        let recv_timeout = if let Some(window) = &self.recovery {
            let window = window
                .lock()
                .map_err(|_| anyhow::anyhow!("recovery lock poisoned"))?;
            recovery_remaining
                .unwrap_or(window.receive_timeout)
                .min(recv_timeout)
        } else {
            recv_timeout
        };
        // Do not let the request timer retransmit a mutation while waiting
        // for its original reply. Peer-disconnect resends are an NNG protocol
        // limitation, so uncertainty still never authorizes automatic retry.
        if self.recovery.is_some() {
            socket.set_opt::<nng::options::protocol::reqrep::ResendTime>(None)?;
        }
        socket
            .set_opt::<nng::options::SendTimeout>(Some(
                recovery_remaining
                    .unwrap_or(COMMAND_SEND_TIMEOUT)
                    .min(COMMAND_SEND_TIMEOUT),
            ))
            .context("Failed to set NNG send timeout")?;
        socket
            .set_opt::<nng::options::RecvTimeout>(Some(recv_timeout))
            .context("Failed to set NNG receive timeout")?;

        // Build the dial URL. inproc:// is same-process only — used by the
        // mock-KiCAD test servers, where it avoids TCP port races entirely.
        let dial_url = if self.socket_path.starts_with("ipc://")
            || self.socket_path.starts_with("tcp://")
            || self.socket_path.starts_with("inproc://")
        {
            self.socket_path.clone()
        } else {
            format!("ipc://{}", self.socket_path)
        };

        let diagnostic_dial_url = crate::redact_endpoint(&dial_url);
        let dial = if recovery_remaining.is_some() {
            socket.dial_async(&dial_url)
        } else {
            socket.dial(&dial_url)
        };
        dial.map_err(|error| {
            let reason = UnreachableReason::from_dial_error(error);
            unreachable_error(
                reason,
                format!(
                    "Cannot connect to KiCad IPC at {diagnostic_dial_url}: {error}. {} Guide: \
                     https://github.com/mixelpixx/Konnect/blob/main/docs/TROUBLESHOOTING.md",
                    reason.explanation()
                ),
            )
        })?;

        // Send request
        let msg = nng::Message::from(request_bytes.as_slice());
        socket.send(msg).map_err(|(_, error)| {
            unreachable_error(
                UnreachableReason::TransportError,
                format!("NNG send failed: {error}"),
            )
        })?;

        // NNG cancels a req0 request when recv times out; a second recv would
        // be IncorrectState. Keep ONE receive alive through both windows and
        // judge lateness by arrival time, without sending the request again.
        let receive_started = std::time::Instant::now();
        let receive_config = (|| -> Result<()> {
            let timeout = if let Some(remaining) = self.recovery_remaining()? {
                remaining
            } else if let Some(window) = &self.recovery {
                recv_timeout
                    + window
                        .lock()
                        .map_err(|_| anyhow::anyhow!("recovery lock poisoned"))?
                        .budget
            } else {
                recv_timeout
            };
            socket.set_opt::<nng::options::RecvTimeout>(Some(timeout))?;
            #[cfg(test)]
            if let Some(waits) = &self.receive_waits {
                let deadline = match &self.recovery {
                    Some(window) => {
                        window
                            .lock()
                            .map_err(|_| anyhow::anyhow!("recovery lock poisoned"))?
                            .deadline
                    }
                    None => None,
                };
                waits
                    .lock()
                    .map_err(|_| anyhow::anyhow!("receive wait log poisoned"))?
                    .push(ReceiveWait {
                        command: type_name.rsplit('.').next().unwrap_or(type_name).into(),
                        started: receive_started,
                        bound: timeout,
                        budgeted: self.recovery.is_some(),
                        deadline,
                    });
            }
            Ok(())
        })();
        receive_config.map_err(|error| {
            error.context(IpcOutcomeUnknown {
                command: type_name.into(),
                reason: "receive configuration failed after send".into(),
            })
        })?;
        let reply = socket.recv().map_err(|e| {
            anyhow::Error::new(IpcOutcomeUnknown {
                command: type_name.to_string(),
                reason: format!("NNG recv failed after send: {e}"),
            })
        })?;
        let late = self.recovery.is_some()
            && recovery_remaining.is_none()
            && receive_started.elapsed() >= recv_timeout;
        if late {
            let mut window = self
                .recovery
                .as_ref()
                .expect("checked recovery")
                .lock()
                .map_err(|_| IpcOutcomeUnknown {
                    command: type_name.into(),
                    reason: "recovery lock poisoned after late reply".into(),
                })?;
            window.deadline = Some(receive_started + recv_timeout + window.budget);
        }

        let response = kiapi::common::ApiResponse::decode(reply.as_slice()).map_err(|error| {
            anyhow::Error::new(IpcOutcomeUnknown {
                command: type_name.to_string(),
                reason: format!("Failed to decode ApiResponse: {error}"),
            })
        })?;

        // A response without an envelope status is malformed, not success.
        let status = response.status.as_ref().ok_or_else(|| IpcOutcomeUnknown {
            command: type_name.to_string(),
            reason: "KiCad IPC response is missing its status".to_string(),
        })?;
        let code = kiapi::common::ApiStatusCode::try_from(status.status).map_err(|_| {
            IpcOutcomeUnknown {
                command: type_name.to_string(),
                reason: "unknown response status code".into(),
            }
        })?;
        if late {
            // BeginCommit has no known id yet; EndCommit may have published.
            // Neither may be followed by a blind drop.
            if type_name.ends_with("BeginCommit") || type_name.ends_with("EndCommit") {
                return Err(anyhow::Error::new(IpcOutcomeUnknown {
                    command: type_name.to_string(),
                    reason: "late transaction-boundary reply; no automatic rollback attempted"
                        .into(),
                }));
            }
            return Err(anyhow::Error::new(LateReply));
        }
        if code != kiapi::common::ApiStatusCode::AsOk {
            let msg = if status.error_message.is_empty() {
                format!("{:?}", code)
            } else {
                status.error_message.clone()
            };
            debug!("[BETA] IPC ← error: {} ({})", msg, code.as_str_name());
            return Err(anyhow::Error::new(ApiStatusError {
                code: code as i32,
                code_name: code.as_str_name().to_string(),
                message: msg,
            }));
        }

        debug!("[BETA] IPC ← OK");
        Ok(response.message)
    }

    // ─── Public API (same interface as before, tools don't change) ───────

    fn recovery_remaining(&self) -> Result<Option<std::time::Duration>> {
        let Some(window) = &self.recovery else {
            return Ok(None);
        };
        let window = window
            .lock()
            .map_err(|_| anyhow::anyhow!("recovery lock poisoned"))?;
        let Some(deadline) = window.deadline else {
            return Ok(None);
        };
        let remaining = deadline.saturating_duration_since(std::time::Instant::now());
        if remaining.is_zero() {
            return Err(anyhow::Error::new(IpcOutcomeUnknown {
                command: "batch recovery".into(),
                reason: "shared recovery deadline exhausted".into(),
            }));
        }
        Ok(Some(remaining))
    }

    /// Opt one exact-board batch into bounded late-reply recovery. Ordinary
    /// calls and other clients keep their existing timeout behavior.
    pub fn run_commit_recovering_in<T>(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        description: &str,
        operation: impl FnOnce(&Self) -> Result<T>,
    ) -> Result<T> {
        self.run_commit_recovering_with_limits(
            document,
            description,
            operation,
            COMMAND_RECV_TIMEOUT,
            std::time::Duration::from_secs(30),
        )
    }

    fn run_commit_recovering_with_limits<T>(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        description: &str,
        operation: impl FnOnce(&Self) -> Result<T>,
        receive_timeout: std::time::Duration,
        budget: std::time::Duration,
    ) -> Result<T> {
        anyhow::ensure!(
            self.get_board_document()? == document,
            "recovery target changed before batch"
        );
        let contents = self.recovery_snapshot_in(document.clone())?;
        let scoped = Self {
            socket_path: self.socket_path.clone(),
            kicad_token: self.kicad_token.clone(),
            client_name: self.client_name.clone(),
            bound_board: std::sync::Mutex::new(
                self.bound_board
                    .lock()
                    .map_err(|_| anyhow::anyhow!("bound board lock poisoned"))?
                    .clone(),
            ),
            recovery: Some(std::sync::Mutex::new(RecoveryWindow {
                document,
                contents,
                receive_timeout,
                budget,
                deadline: None,
            })),
            #[cfg(test)]
            receive_waits: self.receive_waits.clone(),
        };
        scoped.run_commit(description, operation)
    }

    fn recover_late_batch(&self, commit_id: &str) -> Result<()> {
        let window = self.recovery.as_ref().context("no batch recovery window")?;
        let (document, contents) = {
            let window = window
                .lock()
                .map_err(|_| anyhow::anyhow!("recovery lock poisoned"))?;
            (window.document.clone(), window.contents.clone())
        };
        self.recovery_remaining()?;
        anyhow::ensure!(
            self.get_board_document()? == document,
            "recovery target changed before drop"
        );
        self.drop_commit(commit_id)?;
        anyhow::ensure!(
            self.get_board_document()? == document,
            "recovery target changed after drop"
        );
        let observed = self.recovery_snapshot_in(document)?;
        self.recovery_remaining()?;
        anyhow::ensure!(observed == contents, "live snapshot differs after rollback");
        Ok(())
    }

    fn recovery_snapshot_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<String> {
        let response = unpack_required::<kiapi::common::commands::SavedDocumentResponse>(
            self.send_command(
                &kiapi::common::commands::SaveDocumentToString {
                    document: Some(document.clone()),
                },
                "kiapi.common.commands.SaveDocumentToString",
            )?,
            "SaveDocumentToString",
        )?;
        anyhow::ensure!(
            response.document.as_ref() == Some(&document),
            "snapshot response names a different or missing document"
        );
        anyhow::ensure!(
            !response.contents.is_empty(),
            "KiCad returned an empty recovery snapshot"
        );
        Ok(response.contents)
    }

    /// Check if KiCAD is reachable.
    pub fn ping(&self) -> Result<bool> {
        Ok(self.ping_outcome().is_responsive())
    }

    /// Ping KiCad and report why it did not answer, when it did not.
    ///
    /// A request that never arrived ([`PingOutcome::Unreachable`]) is kept
    /// apart from one that did not complete and may have arrived
    /// ([`PingOutcome::RequestFailed`]),
    /// and only the former carries an [`UnreachableReason`].
    pub fn ping_outcome(&self) -> PingOutcome {
        let ping = kiapi::common::commands::Ping {};
        match self.send_command(&ping, "kiapi.common.commands.Ping") {
            Ok(_) => PingOutcome::Responsive,
            Err(e) => {
                // The address, because a failed ping never reaches a caller as
                // an error: callers that keep only `ping()`'s `false` leave the
                // server log as the one record of which endpoint went unheard.
                warn!(
                    "[BETA] Ping to {} failed: {}",
                    if self.socket_path.is_empty() {
                        "<unconfigured socket>".to_string()
                    } else {
                        crate::redact_endpoint(&self.socket_path)
                    },
                    e
                );
                // An unreachable failure's outermost context is already the
                // whole sentence; the chain below it is only the marker.
                match unreachable_reason(&e) {
                    Some(reason) => PingOutcome::Unreachable {
                        reason,
                        message: e.to_string(),
                    },
                    None => PingOutcome::RequestFailed {
                        message: format!("{e:#}"),
                    },
                }
            }
        }
    }

    /// Observe the running KiCad version through the typed IPC command.
    pub fn get_kicad_version(&self) -> Result<IpcKiCadVersion> {
        let command = kiapi::common::commands::GetVersion {};
        let response = unpack_required::<kiapi::common::commands::GetVersionResponse>(
            self.send_command(&command, "kiapi.common.commands.GetVersion")?,
            "GetVersion",
        )?;
        let version = response
            .version
            .context("GetVersion response did not contain a KiCad version")?;
        Ok(IpcKiCadVersion {
            major: version.major,
            minor: version.minor,
            patch: version.patch,
            full_version: version.full_version,
        })
    }

    /// Query open documents for one explicit editor type.
    pub fn get_open_documents_for(
        &self,
        editor: IpcEditorKind,
    ) -> Result<Vec<kiapi::common::types::DocumentSpecifier>> {
        self.get_open_documents_within(editor, COMMAND_RECV_TIMEOUT)
    }

    /// As [`Self::get_open_documents_for`], waiting at most `recv_timeout`
    /// for KiCad's reply.
    fn get_open_documents_within(
        &self,
        editor: IpcEditorKind,
        recv_timeout: std::time::Duration,
    ) -> Result<Vec<kiapi::common::types::DocumentSpecifier>> {
        let document_type = match editor {
            IpcEditorKind::Schematic => kiapi::common::types::DocumentType::DoctypeSchematic,
            IpcEditorKind::Pcb => kiapi::common::types::DocumentType::DoctypePcb,
        };
        let command = kiapi::common::commands::GetOpenDocuments {
            r#type: document_type as i32,
        };
        let response = unpack_required::<kiapi::common::commands::GetOpenDocumentsResponse>(
            self.send_command_within(
                &command,
                "kiapi.common.commands.GetOpenDocuments",
                recv_timeout,
            )?,
            "GetOpenDocuments",
        )?;
        Ok(response.documents)
    }

    /// Observe the editor/document surface exposed by the configured endpoint.
    ///
    /// KiCad 10 does not expose a stable typed query for the foreground frame,
    /// active document, or active schematic sheet. Those facts remain null and
    /// the capability matrix states why; open-document order is never treated
    /// as active state.
    pub fn observe_editor_state(&self) -> Result<IpcEditorStateObservation> {
        let version = self.get_kicad_version()?;
        let editors = [IpcEditorKind::Schematic, IpcEditorKind::Pcb]
            .into_iter()
            .map(|editor| self.observe_editor(editor, &version))
            .collect::<Result<Vec<_>>>()?;
        Ok(IpcEditorStateObservation {
            kicad_version: version,
            evidence_source: "kicad_ipc".to_string(),
            editors,
            active_editor: None,
            active_document: None,
            active_sheet_instance: None,
            limitations: vec![
                "The configured IPC endpoint cannot enumerate every running KiCad frame or endpoint."
                    .to_string(),
                "KiCad 10 exposes no stable typed foreground-frame, active-document, or active-sheet query; open-document order is not active-state evidence."
                    .to_string(),
            ],
        })
    }

    /// Read the selection for one exact live editor/document/sheet context.
    ///
    /// The requested identity is matched against `GetOpenDocuments` before
    /// and after `GetSelection`. KiCad's `SelectionResponse` has no response
    /// header, so this bounded document readback is the freshness boundary:
    /// a disappeared or retargeted document is never reported as a valid
    /// selection from the caller's context.
    pub fn observe_selection(
        &self,
        requested: &IpcEditorDocument,
    ) -> Result<IpcSelectionObservation> {
        let before = self.resolve_selection_document(requested)?;
        let command = kiapi::common::commands::GetSelection {
            header: Some(header_for(before.clone())),
            types: Vec::new(),
        };
        let response = unpack_required::<kiapi::common::commands::SelectionResponse>(
            self.send_command(&command, "kiapi.common.commands.GetSelection")?,
            "GetSelection",
        )?;
        let selected_objects = response
            .items
            .iter()
            .map(|item| decode_selected_object(requested.editor, item))
            .collect::<Result<Vec<_>>>()?;

        let after = self
            .resolve_selection_document(requested)
            .map_err(|error| {
                let (candidates, reason) = IpcSelectionObservationError::from_error(&error)
                    .map(|selection| (selection.candidates.clone(), selection.reason.clone()))
                    .unwrap_or_else(|| (Vec::new(), error.to_string()));
                anyhow::Error::new(IpcSelectionObservationError {
                    kind: IpcSelectionObservationErrorKind::StaleEditorState,
                    editor: requested.editor,
                    requested: editor_document_label(requested),
                    candidates,
                    reason: format!("document context changed during selection readback: {reason}"),
                })
            })?;
        if before != after {
            return Err(anyhow::Error::new(IpcSelectionObservationError {
                kind: IpcSelectionObservationErrorKind::StaleEditorState,
                editor: requested.editor,
                requested: editor_document_label(requested),
                candidates: vec![document_specifier_label(&after)],
                reason: "document identity changed during selection readback".to_string(),
            }));
        }

        Ok(IpcSelectionObservation {
            project: requested.project.clone(),
            document: requested.clone(),
            editor: requested.editor,
            sheet_instance_path: requested.sheet_instance_path.clone(),
            selected_objects,
            evidence_source: "kicad_ipc_get_selection_with_document_readback".to_string(),
        })
    }

    /// Mutate one exact editor selection and prove the complete resulting set
    /// through a fresh typed `GetSelection` observation.
    pub fn mutate_selection(
        &self,
        requested: &IpcEditorDocument,
        operation: IpcSelectionMutation,
        requested_kiids: &[String],
    ) -> Result<IpcSelectionMutationResult> {
        let mut unique = BTreeSet::new();
        if requested_kiids.iter().any(|kiid| kiid.is_empty()) {
            return Err(selection_mutation_error(
                operation,
                requested_kiids,
                Vec::new(),
                Vec::new(),
                IpcSelectionMutationErrorKind::InvalidRequest,
                "selection KIIDs must not be empty",
            ));
        }
        if requested_kiids.iter().any(|kiid| !unique.insert(kiid)) {
            return Err(selection_mutation_error(
                operation,
                requested_kiids,
                Vec::new(),
                Vec::new(),
                IpcSelectionMutationErrorKind::InvalidRequest,
                "selection mutation contains a duplicate KIID",
            ));
        }
        match operation {
            IpcSelectionMutation::Clear if !requested_kiids.is_empty() => {
                return Err(selection_mutation_error(
                    operation,
                    requested_kiids,
                    Vec::new(),
                    Vec::new(),
                    IpcSelectionMutationErrorKind::InvalidRequest,
                    "clear selection does not accept object KIIDs",
                ));
            }
            IpcSelectionMutation::Add | IpcSelectionMutation::Remove
                if requested_kiids.is_empty() =>
            {
                return Err(selection_mutation_error(
                    operation,
                    requested_kiids,
                    Vec::new(),
                    Vec::new(),
                    IpcSelectionMutationErrorKind::InvalidRequest,
                    "add and remove selection require at least one object KIID",
                ));
            }
            _ => {}
        }

        let before = self.observe_selection(requested)?;
        let document = self.resolve_selection_document(requested)?;
        let items = requested_kiids
            .iter()
            .map(|kiid| kiapi::common::types::Kiid {
                value: kiid.clone(),
            })
            .collect::<Vec<_>>();
        let response = match operation {
            IpcSelectionMutation::Clear => self.send_command(
                &kiapi::common::commands::ClearSelection {
                    header: Some(header_for(document)),
                },
                "kiapi.common.commands.ClearSelection",
            )?,
            IpcSelectionMutation::Add => self.send_command(
                &kiapi::common::commands::AddToSelection {
                    header: Some(header_for(document)),
                    items,
                },
                "kiapi.common.commands.AddToSelection",
            )?,
            IpcSelectionMutation::Remove => self.send_command(
                &kiapi::common::commands::RemoveFromSelection {
                    header: Some(header_for(document)),
                    items,
                },
                "kiapi.common.commands.RemoveFromSelection",
            )?,
        };
        let _: kiapi::common::commands::SelectionResponse =
            unpack_required(response, "selection mutation")?;
        let after = self.observe_selection(requested)?;

        let before_kiids = selection_kiids(&before);
        let after_kiids = selection_kiids(&after);
        let mut expected = before_kiids.iter().cloned().collect::<BTreeSet<_>>();
        match operation {
            IpcSelectionMutation::Clear => expected.clear(),
            IpcSelectionMutation::Add => expected.extend(requested_kiids.iter().cloned()),
            IpcSelectionMutation::Remove => {
                for kiid in requested_kiids {
                    expected.remove(kiid);
                }
            }
        }
        let expected_kiids = expected.into_iter().collect::<Vec<_>>();
        if expected_kiids != after_kiids {
            return Err(selection_mutation_error(
                operation,
                requested_kiids,
                before_kiids,
                after_kiids,
                IpcSelectionMutationErrorKind::ReadbackMismatch,
                "post-operation GetSelection did not match the requested exact set transition",
            ));
        }

        Ok(IpcSelectionMutationResult {
            operation,
            requested_kiids: requested_kiids.to_vec(),
            before,
            after,
            evidence_source: "kicad_ipc_selection_mutation_with_get_selection_readback".to_string(),
        })
    }

    /// Prove that one exact editor/document/sheet identity is currently open.
    ///
    /// This is the read-only context gate used by semantic target resolution;
    /// it shares the same no-fallback matching rules as selection observation
    /// without issuing a selection query.
    pub fn observe_exact_open_document(
        &self,
        requested: &IpcEditorDocument,
    ) -> Result<IpcEditorDocument> {
        let document = self.resolve_selection_document(requested)?;
        editor_document_from_specifier(requested.editor, document)
    }

    fn resolve_selection_document(
        &self,
        requested: &IpcEditorDocument,
    ) -> Result<kiapi::common::types::DocumentSpecifier> {
        let raw_documents = self.get_open_documents_for(requested.editor)?;
        let mut documents = Vec::with_capacity(raw_documents.len());
        for raw in raw_documents {
            let observed = editor_document_from_specifier(requested.editor, raw.clone())?;
            documents.push((raw, observed));
        }

        let candidate_labels = documents
            .iter()
            .map(|(_, document)| editor_document_label(document))
            .collect::<Vec<_>>();
        let same_project = documents
            .iter()
            .filter(|(_, document)| document.project == requested.project)
            .collect::<Vec<_>>();
        if same_project.is_empty() && !documents.is_empty() {
            return Err(selection_target_error(
                IpcSelectionObservationErrorKind::WrongProject,
                requested,
                candidate_labels,
                "no open document belongs to the requested project",
            ));
        }

        let exact = same_project
            .into_iter()
            .filter(|(_, document)| selection_document_identity_matches(requested, document))
            .collect::<Vec<_>>();
        if exact.is_empty() {
            let kind = match requested.editor {
                IpcEditorKind::Schematic => IpcSelectionObservationErrorKind::WrongSheetInstance,
                IpcEditorKind::Pcb => IpcSelectionObservationErrorKind::WrongDocument,
            };
            return Err(selection_target_error(
                kind,
                requested,
                candidate_labels,
                "the exact requested document or sheet instance is not open",
            ));
        }
        if exact.len() != 1 {
            return Err(selection_target_error(
                IpcSelectionObservationErrorKind::AmbiguousDocument,
                requested,
                exact
                    .iter()
                    .map(|(_, document)| editor_document_label(document))
                    .collect(),
                "KiCad returned duplicate exact document identities",
            ));
        }
        Ok(exact[0].0.clone())
    }

    fn observe_editor(
        &self,
        editor: IpcEditorKind,
        version: &IpcKiCadVersion,
    ) -> Result<IpcEditorObservation> {
        let documents = match self.get_open_documents_for(editor) {
            Ok(documents) => documents,
            Err(error) => {
                if let Some(status) = ApiStatusError::from_error(&error) {
                    if status.is_unsupported() {
                        return Ok(IpcEditorObservation {
                            editor,
                            addressable: false,
                            documents: Vec::new(),
                            capabilities: editor_capabilities(editor, version, false),
                            unavailable_reason: Some(format!(
                                "GetOpenDocuments is {} on this endpoint",
                                status.code_name
                            )),
                        });
                    }
                }
                return Err(error);
            }
        };

        let documents = documents
            .into_iter()
            .map(|document| editor_document_from_specifier(editor, document))
            .collect::<Result<Vec<_>>>()?;
        Ok(IpcEditorObservation {
            editor,
            addressable: true,
            documents,
            capabilities: editor_capabilities(editor, version, true),
            unavailable_reason: None,
        })
    }

    /// Get the list of open documents (boards).
    pub fn get_open_documents(&self) -> Result<Vec<kiapi::common::types::DocumentSpecifier>> {
        self.get_open_documents_for(IpcEditorKind::Pcb)
    }

    /// Resolve the filenames of every open PCB document, including relative
    /// document identifiers whose project specifier supplies the directory.
    pub fn get_open_board_paths(&self) -> Result<Vec<PathBuf>> {
        self.get_open_board_paths_within(COMMAND_RECV_TIMEOUT)
    }

    /// As [`Self::get_open_board_paths`], waiting at most `recv_timeout` for
    /// KiCad's reply.
    pub fn get_open_board_paths_within(
        &self,
        recv_timeout: std::time::Duration,
    ) -> Result<Vec<PathBuf>> {
        Ok(self
            .get_open_documents_within(IpcEditorKind::Pcb, recv_timeout)?
            .iter()
            .filter_map(board_document_path)
            .collect())
    }

    /// Get the uniquely targeted PCB document for generic board helpers.
    ///
    /// Once [`Self::find_open_board`] binds a requested board, this re-observes
    /// the open-document set and carries the same typed target forward. It
    /// never substitutes the first board in KiCad's list.
    fn get_board_document(&self) -> Result<kiapi::common::types::DocumentSpecifier> {
        let docs = self.get_open_documents()?;
        let bound = self
            .bound_board
            .lock()
            .map_err(|_| anyhow::anyhow!("bound board target lock is poisoned"))?
            .clone();

        if let Some(bound) = bound {
            return match select_requested_board(&docs, &bound.requested) {
                Ok(document) => {
                    self.bind_board(bound.requested, document.clone())?;
                    Ok(document)
                }
                Err(
                    error @ (BoardTargetError::AmbiguousDocument { .. }
                    | BoardTargetError::UnresolvedDocumentIdentities { .. }),
                ) => Err(anyhow::Error::new(error)),
                Err(_) => Err(anyhow::Error::new(BoardTargetError::StaleDocument {
                    requested: bound.requested.display().to_string(),
                    previously_bound: board_document_label(&bound.document),
                    open_documents: board_document_labels(&docs),
                })),
            };
        }

        match docs.as_slice() {
            [] => Err(anyhow::Error::new(BoardTargetError::NoOpenDocuments {
                requested: "<unspecified>".to_string(),
            })),
            [document] => {
                let path = board_document_identity(document).map_err(|reason| {
                    anyhow::Error::new(BoardTargetError::UnresolvedDocumentIdentities {
                        requested: "<unspecified>".to_string(),
                        reasons: vec![reason],
                    })
                })?;
                self.bind_board(path, document.clone())?;
                Ok(document.clone())
            }
            _ => Err(anyhow::Error::new(BoardTargetError::AmbiguousDocument {
                requested: "<unspecified>".to_string(),
                candidates: board_document_labels(&docs),
            })),
        }
    }

    /// Find the open document matching `requested`, so a path-bearing MCP
    /// request operates on the board it names — not whichever board happens
    /// to be first in KiCad's open-document list. Live verification caught
    /// exactly this: with the user's own project focused and the target
    /// board open behind it, first-document targeting either fails or, worse,
    /// would mutate the wrong board.
    pub fn find_open_board(
        &self,
        requested: &Path,
    ) -> Result<kiapi::common::types::DocumentSpecifier> {
        self.find_open_board_within(requested, COMMAND_RECV_TIMEOUT)
    }

    /// As [`Self::find_open_board`], waiting at most `recv_timeout` for
    /// KiCad's list of open documents. For a caller asking several endpoints
    /// which of them holds a board, where one that never answers must not
    /// hold up the rest for the default bound.
    pub fn find_open_board_within(
        &self,
        requested: &Path,
        recv_timeout: std::time::Duration,
    ) -> Result<kiapi::common::types::DocumentSpecifier> {
        let docs = self.get_open_documents_within(IpcEditorKind::Pcb, recv_timeout)?;
        let document = select_requested_board(&docs, requested).map_err(anyhow::Error::new)?;
        self.bind_board(requested.to_path_buf(), document.clone())?;
        Ok(document)
    }

    fn bind_board(
        &self,
        requested: PathBuf,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<()> {
        let mut bound = self
            .bound_board
            .lock()
            .map_err(|_| anyhow::anyhow!("bound board target lock is poisoned"))?;
        if let Some(previous) = bound.as_ref() {
            if previous.document != document {
                return Err(anyhow::Error::new(BoardTargetError::StaleDocument {
                    requested: requested.display().to_string(),
                    previously_bound: board_document_label(&previous.document),
                    open_documents: vec![board_document_label(&document)],
                }));
            }
        }
        *bound = Some(BoundBoardTarget {
            requested,
            document,
        });
        Ok(())
    }

    /// Fail closed unless the requested board is open in the IPC session.
    pub fn ensure_board_is_active(&self, requested: &Path) -> Result<()> {
        self.find_open_board(requested).map(|_| ())
    }

    /// Serialize the first open PCB through KiCad itself.
    ///
    /// This is a read-only IPC snapshot. It deliberately does not read the
    /// on-disk file, which may lag behind unsaved editor state.
    pub fn save_document_to_string(&self) -> Result<String> {
        self.save_document_to_string_in(self.get_board_document()?)
    }

    /// As [`Self::save_document_to_string`], targeting one proven-open board.
    pub fn save_document_to_string_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<String> {
        let command = kiapi::common::commands::SaveDocumentToString {
            document: Some(document),
        };
        let response = unpack_required::<kiapi::common::commands::SavedDocumentResponse>(
            self.send_command(&command, "kiapi.common.commands.SaveDocumentToString")?,
            "SaveDocumentToString",
        )?;
        if response.contents.is_empty() {
            anyhow::bail!("KiCad returned an empty PCB snapshot");
        }
        Ok(response.contents)
    }

    /// Get all nets on the board.
    pub fn get_nets(&self) -> Result<Vec<IpcNet>> {
        self.get_nets_in(self.get_board_document()?)
    }

    /// As [`Self::get_nets`], targeting a specific open document.
    pub fn get_nets_in(&self, doc: kiapi::common::types::DocumentSpecifier) -> Result<Vec<IpcNet>> {
        let cmd = kiapi::board::commands::GetNets {
            board: Some(doc),
            netclass_filter: vec![],
        };
        let response_any = self.send_command(&cmd, "kiapi.board.commands.GetNets")?;
        if let Some(any) = response_any {
            let resp: kiapi::board::commands::NetsResponse = unpack_any(&any)?;
            Ok(resp
                .nets
                .iter()
                .map(|n| IpcNet {
                    name: n.name.clone(),
                    netcode: n.code.as_ref().map(|c| c.value).unwrap_or(0),
                })
                .collect())
        } else {
            Ok(vec![])
        }
    }

    /// Return the effective merged routing rules for every connected net in
    /// one open board.
    ///
    /// KiCad performs the class-priority merge. Konnect preserves missing
    /// protobuf values as `None` so callers can fail closed.
    pub fn get_effective_routing_rules_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<IpcEffectiveRoutingRules> {
        let nets = self.get_nets_in(document)?;
        if nets.is_empty() {
            return Ok(IpcEffectiveRoutingRules::new());
        }
        let command = kiapi::board::commands::GetNetClassForNets {
            net: nets
                .iter()
                .map(|net| kiapi::board::types::Net {
                    code: Some(kiapi::board::types::NetCode { value: net.netcode }),
                    name: net.name.clone(),
                })
                .collect(),
        };
        let response = unpack_required::<kiapi::board::commands::NetClassForNetsResponse>(
            self.send_command(&command, "kiapi.board.commands.GetNetClassForNets")?,
            "GetNetClassForNets",
        )?;

        let mut rules = IpcEffectiveRoutingRules::new();
        for net in nets.into_iter().filter(|net| !net.name.is_empty()) {
            let class = response.classes.get(&net.name).with_context(|| {
                format!(
                    "KiCad returned no effective netclass for net '{}'",
                    net.name
                )
            })?;
            let board = class.board.as_ref();
            let via_stack = board.and_then(|settings| settings.via_stack.as_ref());
            let via_diameter_mm = via_stack.and_then(|stack| {
                stack
                    .copper_layers
                    .iter()
                    .filter_map(|layer| layer.size.as_ref())
                    .map(|size| nm_to_mm(size.x_nm.max(size.y_nm)))
                    .filter(|diameter| diameter.is_finite() && *diameter > 0.0)
                    .reduce(f64::max)
            });
            let via_drill_mm = via_stack
                .and_then(|stack| stack.drill.as_ref())
                .and_then(|drill| drill.diameter.as_ref())
                .map(|diameter| nm_to_mm(diameter.x_nm.max(diameter.y_nm)))
                .filter(|diameter| diameter.is_finite() && *diameter > 0.0);
            let class_name = if class.name.is_empty() {
                class.constituents.join("+")
            } else {
                class.name.clone()
            };
            rules.insert(
                net.name,
                IpcRoutingRules {
                    class_name,
                    constituents: class.constituents.clone(),
                    track_width_mm: board
                        .and_then(|settings| settings.track_width.as_ref())
                        .map(|distance| nm_to_mm(distance.value_nm))
                        .filter(|value| value.is_finite() && *value > 0.0),
                    clearance_mm: board
                        .and_then(|settings| settings.clearance.as_ref())
                        .map(|distance| nm_to_mm(distance.value_nm))
                        .filter(|value| value.is_finite() && *value >= 0.0),
                    via_diameter_mm,
                    via_drill_mm,
                },
            );
        }
        Ok(rules)
    }

    /// Get board items by type.
    pub fn get_items(
        &self,
        item_type: kiapi::common::types::KiCadObjectType,
    ) -> Result<Vec<prost_types::Any>> {
        self.get_items_in(self.get_board_document()?, item_type)
    }

    /// Read native item boxes for an exact document. Missing, duplicated or
    /// unexpected IDs are not geometry evidence (KiCad omits unresolved IDs).
    pub fn get_item_boxes_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        ids: &[String],
    ) -> Result<std::collections::BTreeMap<String, kiapi::common::types::Box2>> {
        let expected: std::collections::BTreeSet<_> = ids.iter().cloned().collect();
        anyhow::ensure!(
            expected.len() == ids.len(),
            "duplicate bounding-box request IDs"
        );
        if ids.is_empty() {
            return Ok(Default::default());
        }
        let command = kiapi::common::commands::GetBoundingBox {
            header: Some(header_for(document)),
            items: ids
                .iter()
                .map(|id| kiapi::common::types::Kiid { value: id.clone() })
                .collect(),
            mode: kiapi::common::commands::BoundingBoxMode::BbmItemOnly as i32,
        };
        let response = unpack_required::<kiapi::common::commands::GetBoundingBoxResponse>(
            self.send_command(&command, "kiapi.common.commands.GetBoundingBox")?,
            "GetBoundingBox",
        )?;
        anyhow::ensure!(
            response.items.len() == ids.len() && response.boxes.len() == ids.len(),
            "incomplete native bounding-box response"
        );
        let mut boxes = std::collections::BTreeMap::new();
        for (id, bounds) in response.items.into_iter().zip(response.boxes) {
            anyhow::ensure!(
                expected.contains(&id.value),
                "unexpected bounding-box ID {}",
                id.value
            );
            let size = bounds.size.as_ref().context("bounding box missing size")?;
            anyhow::ensure!(
                bounds.position.is_some() && size.x_nm >= 0 && size.y_nm >= 0,
                "invalid native bounding box"
            );
            anyhow::ensure!(
                boxes.insert(id.value, bounds).is_none(),
                "duplicate native bounding-box ID"
            );
        }
        Ok(boxes)
    }

    /// As [`Self::get_items`], targeting a specific open document.
    pub fn get_items_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        item_type: kiapi::common::types::KiCadObjectType,
    ) -> Result<Vec<prost_types::Any>> {
        self.get_items_of_types_in(document, &[item_type])
    }

    /// As [`Self::get_items_in`], asking for several types at once.
    ///
    /// `GetItems.types` is repeated, and every `send_command` dials a fresh NNG
    /// socket, so one request for four types costs a quarter of what four
    /// requests do against a KiCad that may be mid-refill. Items come back in
    /// KiCad's own order, not grouped by type — callers dispatch on
    /// `type_url`.
    pub fn get_items_of_types_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        item_types: &[kiapi::common::types::KiCadObjectType],
    ) -> Result<Vec<prost_types::Any>> {
        let header = header_for(document);
        let cmd = kiapi::common::commands::GetItems {
            header: Some(header),
            types: item_types.iter().map(|t| *t as i32).collect(),
        };
        let response_any = self.send_command(&cmd, "kiapi.common.commands.GetItems")?;
        if let Some(any) = response_any {
            let resp: kiapi::common::commands::GetItemsResponse = unpack_any(&any)?;
            // Without this a failed request is indistinguishable from an empty
            // board, and one failure now zeroes every type in the batch.
            ensure_item_request_ok(resp.status, "item retrieval")?;
            Ok(resp.items)
        } else {
            Ok(vec![])
        }
    }

    /// List all footprints on the board.
    pub fn list_footprints(&self) -> Result<Vec<IpcFootprint>> {
        self.list_footprints_in(self.get_board_document()?)
    }

    /// As [`Self::list_footprints`], targeting a specific open document.
    pub fn list_footprints_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<Vec<IpcFootprint>> {
        let items = self.get_items_in(
            document,
            kiapi::common::types::KiCadObjectType::KotPcbFootprint,
        )?;
        let mut footprints = Vec::new();
        for item in &items {
            if let Ok(fp) = kiapi::board::types::FootprintInstance::decode(item.value.as_slice()) {
                let pos = fp.position.as_ref();
                let ref_text = fp
                    .reference_field
                    .as_ref()
                    .and_then(|f| f.text.as_ref())
                    .and_then(|bt| bt.text.as_ref())
                    .map(|t| t.text.clone())
                    .unwrap_or_default();
                let val_text = fp
                    .value_field
                    .as_ref()
                    .and_then(|f| f.text.as_ref())
                    .and_then(|bt| bt.text.as_ref())
                    .map(|t| t.text.clone())
                    .unwrap_or_default();
                let lib_id = fp
                    .definition
                    .as_ref()
                    .and_then(|d| d.id.as_ref())
                    .map(|id| format!("{}:{}", id.library_nickname, id.entry_name))
                    .unwrap_or_default();
                footprints.push(IpcFootprint {
                    reference: ref_text,
                    value: val_text,
                    footprint: lib_id,
                    position: IpcVector2 {
                        x: pos.map(|p| nm_to_mm(p.x_nm)).unwrap_or(0.0),
                        y: pos.map(|p| nm_to_mm(p.y_nm)).unwrap_or(0.0),
                    },
                    rotation: fp
                        .orientation
                        .as_ref()
                        .map(|a| a.value_degrees)
                        .unwrap_or(0.0),
                    layer: layer_enum_to_name(fp.layer).to_string(),
                    uuid: fp
                        .id
                        .as_ref()
                        .map(|id| id.value.clone())
                        .filter(|id| !id.is_empty()),
                });
            }
        }
        Ok(footprints)
    }

    /// Create items on the board.
    ///
    /// `created_items` is documented as the status of each item *to be*
    /// created: a rejected item still occupies a result slot (with e.g.
    /// `ISC_INVALID_DATA` and no item attached), so counting the vector's
    /// length would report phantom successes. Only results whose status is
    /// `ISC_OK` — or whose status was left at the protobuf default while an
    /// item came back, since proto3 cannot distinguish "unset" from an
    /// explicit `ISC_UNKNOWN` — count as created; anything else fails with
    /// KiCad's own per-item reasons. (Outcome semantics follow emolitor's
    /// PR #66.)
    pub fn create_items(&self, items: Vec<prost_types::Any>) -> Result<()> {
        self.create_items_in(self.get_board_document()?, items)
    }

    /// As [`Self::create_items`], handing back the items KiCad actually
    /// created. Their `id` is the only place a caller can learn the KIID KiCad
    /// assigned, since the request carries none.
    pub fn create_items_returning(
        &self,
        items: Vec<prost_types::Any>,
    ) -> Result<Vec<prost_types::Any>> {
        self.create_items_in_returning(self.get_board_document()?, items)
    }

    /// As [`Self::create_items`], targeting a specific open document.
    pub fn create_items_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        items: Vec<prost_types::Any>,
    ) -> Result<()> {
        self.create_items_in_returning(document, items).map(|_| ())
    }

    /// The shared body of [`Self::create_items_in`], returning the created
    /// items rather than discarding them.
    pub fn create_items_in_returning(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        items: Vec<prost_types::Any>,
    ) -> Result<Vec<prost_types::Any>> {
        if items.is_empty() {
            return Ok(Vec::new());
        }
        let expected_count = items.len();
        let header = header_for(document);
        let cmd = kiapi::common::commands::CreateItems {
            header: Some(header),
            items,
            container: None,
        };
        let response = unpack_required::<kiapi::common::commands::CreateItemsResponse>(
            self.send_command(&cmd, "kiapi.common.commands.CreateItems")?,
            "CreateItems",
        )?;
        ensure_item_request_ok(response.status, "item creation")?;
        if response.created_items.is_empty() {
            // KiCad 10.0's observed behaviour for a request it ignores: an
            // IRS_OK response carrying no per-item results at all.
            anyhow::bail!(
                "KiCad created no items: the CreateItems response carried no items at all \
                 ({expected_count} requested)"
            );
        }
        let mut created = 0usize;
        let mut created_items = Vec::new();
        let mut rejections = Vec::new();
        for (index, result) in response.created_items.iter().enumerate() {
            use kiapi::common::commands::ItemStatusCode;
            let code = result
                .status
                .as_ref()
                .map(|status| status.code())
                .unwrap_or(ItemStatusCode::IscUnknown);
            let is_created = match code {
                ItemStatusCode::IscOk => true,
                // A defaulted status is only evidence of success when the
                // created item itself came back alongside it.
                ItemStatusCode::IscUnknown => result.item.is_some(),
                _ => false,
            };
            if is_created {
                created += 1;
                // KiCad echoes the created item back with the KIID it
                // assigned. It is allowed to omit it (an IscOk with no item),
                // so this is best-effort and never gates success.
                if let Some(item) = result.item.clone() {
                    created_items.push(item);
                }
            } else {
                let message = result
                    .status
                    .as_ref()
                    .map(|status| status.error_message.as_str())
                    .filter(|message| !message.is_empty())
                    .unwrap_or("no error message");
                rejections.push(format!("item {index}: {} ({message})", code.as_str_name()));
            }
        }
        if created != expected_count {
            anyhow::bail!(
                "KiCad created {created} of {expected_count} requested items{}{}",
                if rejections.is_empty() { "" } else { ": " },
                rejections.join("; ")
            );
        }
        Ok(created_items)
    }

    /// Update existing items by KIID. Generic wrapper mirroring create_items/delete_items;
    /// each `Any` must be a fully-formed board item with an existing `id` populated.
    pub fn update_items(&self, items: Vec<prost_types::Any>) -> Result<()> {
        self.update_items_in(self.get_board_document()?, items)
    }

    /// As [`Self::update_items`], targeting a specific open document.
    pub fn update_items_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        items: Vec<prost_types::Any>,
    ) -> Result<()> {
        if items.is_empty() {
            return Ok(());
        }
        let expected_count = items.len();
        let header = header_for(document);
        let cmd = kiapi::common::commands::UpdateItems {
            header: Some(header),
            items,
        };
        let response = unpack_required::<kiapi::common::commands::UpdateItemsResponse>(
            self.send_command(&cmd, "kiapi.common.commands.UpdateItems")?,
            "UpdateItems",
        )?;
        ensure_item_request_ok(response.status, "item update")?;
        if response.updated_items.len() != expected_count {
            anyhow::bail!(
                "KiCad returned {} update results for {} requested items",
                response.updated_items.len(),
                expected_count
            );
        }
        for result in response.updated_items {
            let Some(status) = result.status else {
                anyhow::bail!("KiCad returned an update result without item status");
            };
            if status.code() != kiapi::common::commands::ItemStatusCode::IscOk {
                anyhow::bail!(
                    "KiCad item update failed: {} ({})",
                    status.error_message,
                    status.code().as_str_name()
                );
            }
        }
        Ok(())
    }

    /// Delete items by KIID.
    pub fn delete_items(&self, ids: Vec<String>) -> Result<()> {
        if ids.is_empty() {
            return Ok(());
        }
        self.delete_items_in(self.get_board_document()?, ids)
    }

    /// As [`Self::delete_items`], targeting a specific open document — so a
    /// path-bearing request deletes from the board it names, not from whichever
    /// board KiCad lists first.
    pub fn delete_items_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        ids: Vec<String>,
    ) -> Result<()> {
        if ids.is_empty() {
            return Ok(());
        }
        let expected_count = ids.len();
        let mut expected_ids = ids
            .iter()
            .cloned()
            .collect::<std::collections::HashSet<_>>();
        if expected_ids.len() != expected_count {
            anyhow::bail!("delete request contains duplicate item identifiers");
        }
        let header = header_for(document);
        let cmd = kiapi::common::commands::DeleteItems {
            header: Some(header),
            item_ids: ids
                .iter()
                .map(|id| kiapi::common::types::Kiid { value: id.clone() })
                .collect(),
        };
        let response = unpack_required::<kiapi::common::commands::DeleteItemsResponse>(
            self.send_command(&cmd, "kiapi.common.commands.DeleteItems")?,
            "DeleteItems",
        )?;
        ensure_item_request_ok(response.status, "item deletion")?;
        // KiCad 10 builds per-item results in
        // API_HANDLER_EDITOR::handleDeleteItems and then never attaches them
        // to the response, so `deleted_items` comes back empty on every
        // successful delete. Treating that as failure made delete_component
        // report "0 deletion results" for deletions that had in fact happened
        // (#116). An empty list carries no information either way, so callers
        // that need certainty verify the item is gone; a NON-empty list is
        // still validated strictly, so this stays correct if KiCad starts
        // populating it.
        if response.deleted_items.is_empty() {
            return Ok(());
        }
        if response.deleted_items.len() != expected_count {
            anyhow::bail!(
                "KiCad returned {} deletion results for {} requested items",
                response.deleted_items.len(),
                expected_count
            );
        }
        for result in response.deleted_items {
            let status = result.status();
            let id = result
                .id
                .context("KiCad returned a deletion result without an item identifier")?
                .value;
            if !expected_ids.remove(&id) {
                anyhow::bail!("KiCad returned a deletion result for unexpected item '{id}'");
            }
            if status != kiapi::common::commands::ItemDeletionStatus::IdsOk {
                anyhow::bail!(
                    "KiCad failed to delete item '{}': {}",
                    id,
                    status.as_str_name()
                );
            }
        }
        Ok(())
    }

    /// Refill zones on the board.
    pub fn refill_zones(&self) -> Result<()> {
        let doc = self.get_board_document()?;
        let cmd = kiapi::board::commands::RefillZones {
            board: Some(doc),
            zones: vec![],
        };
        self.send_command(&cmd, "kiapi.board.commands.RefillZones")?;
        Ok(())
    }

    /// Wait for the bound board to accept reads after an asynchronous operation.
    /// Only KiCad's explicit AS_BUSY response is retried; mutations are never replayed.
    pub fn wait_for_board_ready(&self, timeout: std::time::Duration) -> Result<()> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            match self.get_board_document() {
                Ok(_) => return Ok(()),
                Err(error) => {
                    let busy = ApiStatusError::from_error(&error).is_some_and(|status| {
                        status.code == kiapi::common::ApiStatusCode::AsBusy as i32
                    });
                    if !busy || std::time::Instant::now() >= deadline {
                        return Err(error.context("board readiness could not be established"));
                    }
                    std::thread::sleep(std::time::Duration::from_millis(50));
                }
            }
        }
    }

    /// Save the open board document.
    pub fn save_board(&self) -> Result<()> {
        let doc = self.get_board_document()?;
        let cmd = kiapi::common::commands::SaveDocument {
            document: Some(doc),
        };
        self.send_command(&cmd, "kiapi.common.commands.SaveDocument")?;
        Ok(())
    }

    /// Save one proven-open board document.
    pub fn save_board_in(&self, document: kiapi::common::types::DocumentSpecifier) -> Result<()> {
        let cmd = kiapi::common::commands::SaveDocument {
            document: Some(document),
        };
        self.send_command(&cmd, "kiapi.common.commands.SaveDocument")?;
        Ok(())
    }

    /// Save the open board, waiting out AS_BUSY (a zone fill in progress)
    /// for up to `timeout`. See [`retry_while_busy`].
    pub fn save_board_when_ready(&self, timeout: std::time::Duration) -> Result<()> {
        retry_while_busy(timeout, || self.save_board())
    }

    /// Ask for a zone refill, waiting out AS_BUSY (an earlier fill still
    /// running) for up to `timeout`. The fill itself runs on in KiCad.
    pub fn refill_zones_when_ready(&self, timeout: std::time::Duration) -> Result<()> {
        retry_while_busy(timeout, || self.refill_zones())
    }

    /// Begin a commit (undo group).
    pub fn begin_commit(&self) -> Result<String> {
        let cmd = kiapi::common::commands::BeginCommit {};
        let response_any = self.send_command(&cmd, "kiapi.common.commands.BeginCommit")?;
        let response: kiapi::common::commands::BeginCommitResponse =
            unpack_required(response_any, "BeginCommit")?;
        let id = response
            .id
            .context("KiCad returned BeginCommit without a commit identifier")?
            .value;
        if id.is_empty() {
            anyhow::bail!("KiCad returned an empty commit identifier");
        }
        Ok(id)
    }

    /// End a commit (push or drop).
    pub fn end_commit(
        &self,
        commit_id: &str,
        action: kiapi::common::commands::CommitAction,
        message: &str,
    ) -> Result<()> {
        let cmd = kiapi::common::commands::EndCommit {
            id: Some(kiapi::common::types::Kiid {
                value: commit_id.to_string(),
            }),
            action: action as i32,
            message: message.to_string(),
        };
        let _: kiapi::common::commands::EndCommitResponse = unpack_required(
            self.send_command(&cmd, "kiapi.common.commands.EndCommit")?,
            "EndCommit",
        )?;
        Ok(())
    }

    /// Push (commit) changes.
    pub fn push_commit(&self, commit_id: &str, description: &str) -> Result<()> {
        self.end_commit(
            commit_id,
            kiapi::common::commands::CommitAction::CmaCommit,
            description,
        )
    }

    /// Drop (rollback) changes.
    pub fn drop_commit(&self, commit_id: &str) -> Result<()> {
        self.end_commit(
            commit_id,
            kiapi::common::commands::CommitAction::CmaDrop,
            "",
        )
    }

    /// Run a multi-step mutation as one KiCad undo transaction.
    ///
    /// Confirmed failures trigger a best-effort drop. An unknown delivered
    /// request does not: a blind drop can race an unfinished mutation or a
    /// commit that was already published. The caller must reconcile live state.
    pub fn run_commit<T>(
        &self,
        description: &str,
        operation: impl FnOnce(&Self) -> Result<T>,
    ) -> Result<T> {
        let commit_id = self.begin_commit()?;
        let operation_result =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| operation(self)));
        match operation_result {
            Err(panic) => {
                if let Err(rollback_error) = self.drop_commit(&commit_id) {
                    return Err(anyhow::Error::new(IpcOutcomeUnknown {
                        command: "EndCommit".to_string(),
                        reason: format!("commit {commit_id}: batch panicked and rollback failed ({rollback_error:#})"),
                    }));
                }
                std::panic::resume_unwind(panic)
            }
            Ok(Ok(value)) => {
                if let Err(commit_error) = self.push_commit(&commit_id, description) {
                    if commit_error.downcast_ref::<IpcOutcomeUnknown>().is_some() {
                        return Err(commit_error).context(format!(
                            "publish outcome unknown for commit {commit_id}; no blind rollback attempted"
                        ));
                    }
                    let rollback_error = self.drop_commit(&commit_id).err();
                    if let Some(rollback_error) = rollback_error {
                        return Err(commit_error.context(IpcOutcomeUnknown {
                            command: "EndCommit".to_string(),
                            reason: format!("commit {commit_id}: publish failed; rollback also failed ({rollback_error:#})"),
                        }));
                    }
                    return Err(commit_error)
                        .context("failed to publish KiCad commit; changes dropped");
                }
                Ok(value)
            }
            Ok(Err(operation_error)) => {
                if operation_error.downcast_ref::<LateReply>().is_some() {
                    return match self.recover_late_batch(&commit_id) {
                        Ok(()) => Err(anyhow::Error::new(IpcBatchRecovered { commit_id })),
                        Err(recovery_error) => Err(operation_error.context(IpcOutcomeUnknown {
                            command: "batch recovery".into(),
                            reason: format!("commit {commit_id}: recovery could not be confirmed ({recovery_error:#})"),
                        })),
                    };
                }
                if operation_error
                    .downcast_ref::<IpcOutcomeUnknown>()
                    .is_some()
                {
                    return Err(operation_error).context(format!(
                        "batch outcome unknown for commit {commit_id}; no blind rollback attempted"
                    ));
                }
                if let Err(rollback_error) = self.drop_commit(&commit_id) {
                    return Err(operation_error.context(IpcOutcomeUnknown {
                        command: "EndCommit".to_string(),
                        reason: format!("commit {commit_id}: operation failed; rollback also failed ({rollback_error:#})"),
                    }));
                }
                Err(operation_error).context("KiCad batch failed; changes dropped")
            }
        }
    }

    // ─── PCB Item Operations (real protobuf implementations) ───────────

    /// Resolve a net name to its net code by querying GetNets.
    pub fn resolve_net_code(&self, net_name: &str) -> Result<i32> {
        self.resolve_net_code_in(self.get_board_document()?, net_name)
    }

    /// As [`Self::resolve_net_code`], targeting a specific open document.
    pub fn resolve_net_code_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        net_name: &str,
    ) -> Result<i32> {
        self.get_nets_in(document)?
            .iter()
            .find(|n| n.name == net_name)
            .map(|n| n.netcode)
            .ok_or_else(|| anyhow::anyhow!("Net '{}' not found on board", net_name))
    }

    /// Find a footprint by reference and return its IpcFootprint + KIID.
    pub fn get_footprint(&self, reference: &str) -> Result<Option<IpcFootprint>> {
        let footprints = self.list_footprints()?;
        Ok(footprints.into_iter().find(|fp| fp.reference == reference))
    }

    /// Read a placed footprint's pads from the open board, or `None` when no
    /// footprint carries `reference`.
    ///
    /// Pads come back in absolute board coordinates, because that is how
    /// KiCad serializes a footprint's children (see the `transform` module) —
    /// the anchor/rotation transform the file path has to apply is already
    /// baked in here.
    pub fn get_footprint_pads_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        reference: &str,
    ) -> Result<Option<Vec<IpcPad>>> {
        let items = self.get_items_in(
            document,
            kiapi::common::types::KiCadObjectType::KotPcbFootprint,
        )?;
        let mut found = None;
        for item in &items {
            if !crate::builders::any_is(item, "kiapi.board.types.FootprintInstance") {
                continue;
            }
            let fp = kiapi::board::types::FootprintInstance::decode(item.value.as_slice())
                .context("KiCad returned an unreadable footprint instance")?;
            if footprint_reference(&fp) != reference {
                continue;
            }
            if found.is_some() {
                anyhow::bail!(
                    "footprint reference '{}' appears more than once on the board",
                    reference
                );
            }

            let definition = fp
                .definition
                .as_ref()
                .with_context(|| format!("footprint '{reference}' has no definition"))?;
            let mut pads = Vec::new();
            for child in &definition.items {
                if !crate::builders::any_is(child, "kiapi.board.types.Pad") {
                    continue;
                }
                let pad = kiapi::board::types::Pad::decode(child.value.as_slice())
                    .with_context(|| format!("footprint '{reference}' has an unreadable pad"))?;
                let position = pad.position.with_context(|| {
                    format!(
                        "footprint '{reference}' pad '{}' has no position",
                        pad.number
                    )
                })?;
                let layers = pad
                    .pad_stack
                    .as_ref()
                    .map(|stack| {
                        stack
                            .layers
                            .iter()
                            .map(|layer| layer_enum_to_name(*layer).to_string())
                            .collect()
                    })
                    .unwrap_or_default();
                let geometry = pad_geometry(&pad);
                let uuid = kiid_value(pad.id.clone());
                pads.push(IpcPad {
                    uuid: (!uuid.is_empty()).then_some(uuid),
                    number: pad.number,
                    x: nm_to_mm(position.x_nm),
                    y: nm_to_mm(position.y_nm),
                    net: pad.net.map(|net| net.name).unwrap_or_default(),
                    layers,
                    pad_type: pad_type_name(pad.r#type),
                    rotation_deg: geometry.rotation_deg,
                    shape: geometry.shape,
                    size: geometry.size,
                    drill: geometry.drill,
                    copper_layers: geometry.copper_layers,
                    corner_rounding_ratio: geometry.corner_rounding_ratio,
                    zone_connection: geometry.zone_connection,
                    thermal: geometry.thermal,
                    thermal_spoke_angle_explicit: None,
                });
            }
            found = Some(pads);
        }
        Ok(found)
    }

    /// Read the board's graphics — shapes, text, textboxes, and dimensions —
    /// from a specific open document.
    ///
    /// Reference images are not included: KiCad 10's `ReferenceImage` message
    /// is an empty placeholder, so the API cannot name one, let alone identify
    /// it for deletion.
    pub fn get_board_graphics_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<Vec<IpcGraphic>> {
        use kiapi::board::types as board;
        use kiapi::common::types::KiCadObjectType as Kot;

        let items = self.get_items_of_types_in(
            document,
            &[
                Kot::KotPcbShape,
                Kot::KotPcbText,
                Kot::KotPcbTextbox,
                Kot::KotPcbDimension,
            ],
        )?;

        let mut graphics = Vec::new();
        for item in &items {
            let graphic = if let Some(shape) =
                decode_as::<board::BoardGraphicShape>(item, "kiapi.board.types.BoardGraphicShape")
            {
                let (kind, origin) = shape_kind_and_origin(shape.shape.as_ref());
                IpcGraphic {
                    uuid: kiid_value(shape.id),
                    kind: kind.to_string(),
                    layer: layer_enum_to_name(shape.layer).to_string(),
                    origin,
                }
            } else if let Some(text) =
                decode_as::<board::BoardText>(item, "kiapi.board.types.BoardText")
            {
                IpcGraphic {
                    uuid: kiid_value(text.id),
                    kind: "text".to_string(),
                    layer: layer_enum_to_name(text.layer).to_string(),
                    origin: text.text.and_then(|t| t.position).map(point_in_mm),
                }
            } else if let Some(textbox) =
                decode_as::<board::BoardTextBox>(item, "kiapi.board.types.BoardTextBox")
            {
                IpcGraphic {
                    uuid: kiid_value(textbox.id),
                    kind: "textbox".to_string(),
                    layer: layer_enum_to_name(textbox.layer).to_string(),
                    origin: textbox.textbox.and_then(|t| t.top_left).map(point_in_mm),
                }
            } else if let Some(dimension) =
                decode_as::<board::Dimension>(item, "kiapi.board.types.Dimension")
            {
                IpcGraphic {
                    uuid: kiid_value(dimension.id),
                    kind: "dimension".to_string(),
                    layer: layer_enum_to_name(dimension.layer).to_string(),
                    origin: dimension.text.and_then(|t| t.position).map(point_in_mm),
                }
            } else {
                continue;
            };
            graphics.push(graphic);
        }
        Ok(graphics)
    }

    /// Read the title block of a specific open document.
    pub fn get_title_block_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<IpcTitleBlock> {
        let cmd = kiapi::common::commands::GetTitleBlockInfo {
            document: Some(document),
        };
        let response = self.send_command(&cmd, "kiapi.common.commands.GetTitleBlockInfo")?;
        let info: kiapi::common::types::TitleBlockInfo =
            unpack_required(response, "GetTitleBlockInfo")?;
        Ok(IpcTitleBlock {
            title: info.title,
            date: info.date,
            revision: info.revision,
            company: info.company,
        })
    }

    /// Find a footprint's KIID by reference.
    fn find_footprint_kiid(&self, reference: &str) -> Result<String> {
        let items = self.get_items(kiapi::common::types::KiCadObjectType::KotPcbFootprint)?;
        for item in &items {
            if let Ok(fp) = kiapi::board::types::FootprintInstance::decode(item.value.as_slice()) {
                let ref_text = fp
                    .reference_field
                    .as_ref()
                    .and_then(|f| f.text.as_ref())
                    .and_then(|bt| bt.text.as_ref())
                    .map(|t| t.text.as_str())
                    .unwrap_or("");
                if ref_text == reference {
                    if let Some(id) = &fp.id {
                        return Ok(id.value.clone());
                    }
                }
            }
        }
        anyhow::bail!("Footprint '{}' not found on board", reference)
    }

    /// Add a track segment to the board.
    #[allow(clippy::too_many_arguments)]
    pub fn add_track(
        &self,
        net_name: &str,
        layer: &str,
        width: f64,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
    ) -> Result<()> {
        self.add_tracks_in(
            self.get_board_document()?,
            net_name,
            layer,
            width,
            &[(x1, y1, x2, y2)],
        )
    }

    /// Add track segments `(x1, y1, x2, y2)` of one net to a specific open
    /// document, in a single `CreateItems`.
    pub fn add_tracks_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        net_name: &str,
        layer: &str,
        width: f64,
        segments: &[(f64, f64, f64, f64)],
    ) -> Result<()> {
        let net_code = self.resolve_net_code_in(document.clone(), net_name)?;
        let items = segments
            .iter()
            .map(|&(x1, y1, x2, y2)| {
                let track =
                    crate::builders::build_track(net_name, net_code, layer, width, x1, y1, x2, y2);
                crate::builders::pack_any(&track, "kiapi.board.types.Track")
            })
            .collect();
        self.create_items_in(document, items)
    }

    /// Add a through via (F.Cu → B.Cu) to the board.
    ///
    /// Uses the protobuf `Via` message via `create_items`, the same path as
    /// [`add_track`](Self::add_track). The previous implementation sent a bare
    /// `(via …)` S-expression through `ParseAndCreateItemsFromString`, which
    /// returned success but never created the via (see `builders::build_via`).
    pub fn add_via(&self, net_name: &str, x: f64, y: f64, drill: f64, pad_size: f64) -> Result<()> {
        let net_code = self.resolve_net_code(net_name)?;
        let via = crate::builders::build_via(net_name, net_code, x, y, drill, pad_size);
        let any = crate::builders::pack_any(&via, "kiapi.board.types.Via");
        self.create_items(vec![any])?;
        Ok(())
    }

    /// Add a copper zone to the live board and refill it, returning the KIID
    /// KiCad assigned if it reported one.
    ///
    /// The refill is part of the operation rather than the caller's problem: a
    /// zone created over IPC arrives unfilled, so without it the user sees an
    /// outline and no copper and reasonably concludes the tool did nothing.
    pub fn add_zone(&self, spec: &crate::builders::ZoneSpec<'_>) -> Result<Option<String>> {
        let net_code = self.resolve_net_code(spec.net_name)?;
        let zone = crate::builders::build_zone(spec, net_code);
        let any = crate::builders::pack_any(&zone, "kiapi.board.types.Zone");
        let created = self.create_items_returning(vec![any])?;
        self.refill_zones()?;
        // Discriminate on the declared type, never on whether a decode happens
        // to succeed — see `builders::any_is` for why that distinction cost
        // every synced footprint its graphics (#244).
        Ok(created
            .iter()
            .find(|item| crate::builders::any_is(item, "kiapi.board.types.Zone"))
            .and_then(|item| kiapi::board::types::Zone::decode(item.value.as_slice()).ok())
            .and_then(|zone| zone.id)
            .map(|id| id.value)
            .filter(|id| !id.is_empty()))
    }

    /// Create several copper zones in one undo step and refill once.
    ///
    /// Every net name is resolved against one `GetNets` answer before
    /// anything is created, so an unknown net refuses the whole batch. The
    /// zones go in as one `CreateItems` inside one commit, then a single
    /// `RefillZones` pours them all. Returns the KIID KiCad gave each zone,
    /// in request order where KiCad reports one.
    pub fn add_zones(
        &self,
        specs: &[crate::builders::ZoneSpec<'_>],
    ) -> Result<Vec<Option<String>>> {
        let nets: std::collections::HashMap<String, i32> = self
            .get_nets()?
            .into_iter()
            .map(|n| (n.name, n.netcode))
            .collect();
        let mut items = Vec::with_capacity(specs.len());
        for spec in specs {
            let code = *nets
                .get(spec.net_name)
                .ok_or_else(|| anyhow::anyhow!("Net '{}' not found on board", spec.net_name))?;
            let zone = crate::builders::build_zone(spec, code);
            items.push(crate::builders::pack_any(&zone, "kiapi.board.types.Zone"));
        }
        let created =
            self.run_commit("Add zones", |client| client.create_items_returning(items))?;
        self.refill_zones()?;
        let mut ids: Vec<Option<String>> = created
            .iter()
            .filter(|item| crate::builders::any_is(item, "kiapi.board.types.Zone"))
            .map(|item| {
                kiapi::board::types::Zone::decode(item.value.as_slice())
                    .ok()
                    .and_then(|zone| zone.id)
                    .map(|id| id.value)
                    .filter(|id| !id.is_empty())
            })
            .collect();
        ids.resize(specs.len(), None);
        Ok(ids)
    }

    /// One BGA-fanout element: a via and the stub track reaching it.
    pub fn apply_fanout(
        &self,
        net_stubs: &[(String, f64, f64, f64, f64)],
        vias: &[(String, f64, f64)],
        layer: &str,
        track_width: f64,
        via_drill: f64,
        via_pad: f64,
    ) -> Result<usize> {
        // Every element in ONE create_items inside one commit: a fanout is a
        // single design decision and must be a single undo step.
        self.run_commit("BGA fanout", |client| {
            let mut items = Vec::with_capacity(net_stubs.len() + vias.len());
            for (net, x1, y1, x2, y2) in net_stubs {
                // Netless copper (a fanout of unconnected BGA pads) uses net
                // code 0 rather than failing name resolution on "".
                let code = if net.is_empty() {
                    0
                } else {
                    client.resolve_net_code(net)?
                };
                let track =
                    crate::builders::build_track(net, code, layer, track_width, *x1, *y1, *x2, *y2);
                items.push(crate::builders::pack_any(&track, "kiapi.board.types.Track"));
            }
            for (net, x, y) in vias {
                let code = if net.is_empty() {
                    0
                } else {
                    client.resolve_net_code(net)?
                };
                let via = crate::builders::build_via(net, code, *x, *y, via_drill, via_pad);
                items.push(crate::builders::pack_any(&via, "kiapi.board.types.Via"));
            }
            let count = items.len();
            client.create_items(items)?;
            Ok(count)
        })
    }

    /// Delete one observed trace segment from the requested board.
    ///
    /// `DeleteItems` accepts any board-item KIID, so the item must first be
    /// proven to belong to the requested board's trace set. KiCad 10 commonly
    /// omits per-item deletion results; a second trace query therefore proves
    /// the observed segment is gone before this reports success.
    pub fn delete_trace_segment_verified(
        &self,
        requested: &Path,
        uuid: &str,
    ) -> Result<Option<IpcTrack>> {
        let document = self.find_open_board(requested)?;
        let before = self.get_tracks_in(document.clone(), None, None)?;
        let Some(track) = before.into_iter().find(|track| track.uuid == uuid) else {
            return Ok(None);
        };

        self.delete_items_in(document.clone(), vec![uuid.to_string()])?;
        let remains = self
            .get_tracks_in(document, None, None)
            .with_context(|| {
                format!(
                    "KiCad accepted deletion of trace segment '{}' but post-delete read-back failed; the deletion may have committed",
                    uuid
                )
            })?
            .into_iter()
            .any(|candidate| candidate.uuid == uuid);
        if remains {
            anyhow::bail!(
                "KiCad accepted deletion of trace segment '{}' but read-back still reports it",
                uuid
            );
        }
        Ok(Some(track))
    }

    /// Delete a board item by UUID.
    ///
    /// This low-level compatibility helper does not verify an item type or
    /// postcondition. User-facing trace deletion must use
    /// [`Self::delete_trace_segment_verified`].
    pub fn delete_track(&self, uuid: &str) -> Result<()> {
        self.delete_items(vec![uuid.to_string()])
    }

    /// Query tracks, optionally filtered by net and/or layer.
    pub fn get_tracks(
        &self,
        net_filter: Option<&str>,
        layer_filter: Option<&str>,
    ) -> Result<Vec<IpcTrack>> {
        self.get_tracks_in(self.get_board_document()?, net_filter, layer_filter)
    }

    /// As [`Self::get_tracks`], targeting one exact open document.
    pub fn get_tracks_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        net_filter: Option<&str>,
        layer_filter: Option<&str>,
    ) -> Result<Vec<IpcTrack>> {
        let items =
            self.get_items_in(document, kiapi::common::types::KiCadObjectType::KotPcbTrace)?;
        let mut tracks = Vec::new();
        for item in &items {
            // KOT_PCB_TRACE is a family selector. KiCad may return vias or
            // other routing members beside straight Track messages, and
            // protobuf decoding is permissive enough to accept compatible
            // bytes under the wrong declared type. Type-check before decode.
            if !crate::builders::any_is(item, "kiapi.board.types.Track") {
                continue;
            }
            if let Ok(track) = kiapi::board::types::Track::decode(item.value.as_slice()) {
                let net_name = track.net.as_ref().map(|n| n.name.as_str()).unwrap_or("");
                let layer_name = layer_enum_to_name(track.layer);

                // Apply net filter
                if let Some(nf) = net_filter {
                    if net_name != nf {
                        continue;
                    }
                }
                // Apply layer filter
                if let Some(lf) = layer_filter {
                    if layer_name != lf {
                        continue;
                    }
                }

                let start = track.start.as_ref();
                let end = track.end.as_ref();
                let uuid = track
                    .id
                    .as_ref()
                    .map(|id| id.value.clone())
                    .unwrap_or_default();
                tracks.push(IpcTrack {
                    uuid,
                    net_name: net_name.to_string(),
                    layer: layer_name.to_string(),
                    width: track
                        .width
                        .as_ref()
                        .map(|w| crate::builders::nm_to_mm(w.value_nm))
                        .unwrap_or(0.25),
                    start: IpcVector2 {
                        x: start
                            .map(|p| crate::builders::nm_to_mm(p.x_nm))
                            .unwrap_or(0.0),
                        y: start
                            .map(|p| crate::builders::nm_to_mm(p.y_nm))
                            .unwrap_or(0.0),
                    },
                    end: IpcVector2 {
                        x: end
                            .map(|p| crate::builders::nm_to_mm(p.x_nm))
                            .unwrap_or(0.0),
                        y: end
                            .map(|p| crate::builders::nm_to_mm(p.y_nm))
                            .unwrap_or(0.0),
                    },
                });
            }
        }
        Ok(tracks)
    }

    /// Move a footprint to a new position.
    pub fn move_footprint(&self, reference: &str, x: f64, y: f64) -> Result<()> {
        // Find the footprint, update position, send UpdateItems
        let items = self.get_items(kiapi::common::types::KiCadObjectType::KotPcbFootprint)?;
        for item in &items {
            if let Ok(mut fp) =
                kiapi::board::types::FootprintInstance::decode(item.value.as_slice())
            {
                let ref_text = fp
                    .reference_field
                    .as_ref()
                    .and_then(|f| f.text.as_ref())
                    .and_then(|bt| bt.text.as_ref())
                    .map(|t| t.text.as_str())
                    .unwrap_or("");
                if ref_text == reference {
                    let old = fp.position.unwrap_or_default();
                    let new_pos = crate::builders::vec2(x, y);
                    fp.position = Some(new_pos);
                    // KiCAD carries the footprint's children (pads, silk,
                    // text) in absolute board coordinates and re-creates them
                    // verbatim on update, so they must be shifted along with
                    // the anchor (issue #23).
                    crate::transform::transform_footprint_children(
                        &mut fp,
                        &crate::transform::Xform::Translate {
                            dx_nm: new_pos.x_nm - old.x_nm,
                            dy_nm: new_pos.y_nm - old.y_nm,
                        },
                    )?;
                    let any = crate::builders::pack_any(&fp, "kiapi.board.types.FootprintInstance");
                    self.update_items(vec![any])?;
                    return Ok(());
                }
            }
        }
        anyhow::bail!("Footprint '{}' not found", reference)
    }

    /// List the graphic items inside a placed footprint.
    ///
    /// Points come back in footprint-local millimetres — the coordinates the
    /// `.kicad_mod` shows — not the absolute board coordinates KiCad carries
    /// them in over IPC. See `set_footprint_graphic_points` for why.
    pub fn list_footprint_graphics(&self, reference: &str) -> Result<Vec<IpcFootprintGraphic>> {
        let (fp, _) = self.find_footprint_instance(reference)?;
        let (anchor, angle) = footprint_frame(&fp);
        let to_local = crate::transform::Xform::Rotate {
            cx_nm: anchor.0,
            cy_nm: anchor.1,
            delta_deg: -angle,
        };

        let mut out = Vec::new();
        for any in &fp
            .definition
            .as_ref()
            .map(|d| d.items.clone())
            .unwrap_or_default()
        {
            if !crate::builders::any_is(any, "kiapi.board.types.BoardGraphicShape") {
                continue;
            }
            let Ok(shape) = kiapi::board::types::BoardGraphicShape::decode(any.value.as_slice())
            else {
                continue;
            };
            let Some(geometry) = shape.shape.as_ref().and_then(|s| s.geometry.as_ref()) else {
                continue;
            };
            let uuid = shape
                .id
                .as_ref()
                .map(|k| k.value.clone())
                .unwrap_or_default();
            let kind = geometry_kind(geometry).to_string();
            let (outlines, holes) = polygon_extent(geometry);
            out.push(IpcFootprintGraphic {
                editable: !uuid.is_empty()
                    && match kind.as_str() {
                        "polygon" => outlines == 1 && holes == 0,
                        "segment" | "arc" | "circle" => true,
                        _ => false,
                    },
                uuid,
                kind,
                outlines,
                holes,
                layer: layer_enum_to_name(shape.layer).to_string(),
                points: geometry_points(geometry)
                    .into_iter()
                    .map(|(x, y)| {
                        let (lx, ly) = to_local.point(x, y);
                        IpcVector2 {
                            x: nm_to_mm(lx - anchor.0),
                            y: nm_to_mm(ly - anchor.1),
                        }
                    })
                    .collect(),
            });
        }
        Ok(out)
    }

    /// Replace the vertices of one graphic item inside a placed footprint.
    ///
    /// `points_mm` are footprint-local, matching what the `.kicad_mod` shows.
    /// KiCad carries a footprint's children in absolute board coordinates over
    /// IPC and re-creates them verbatim on update (the same reason
    /// `move_footprint` has to shift them), so they are rotated by the
    /// instance's orientation and translated onto its position here rather
    /// than making every caller redo that arithmetic against the wrong frame.
    pub fn set_footprint_graphic_points(
        &self,
        reference: &str,
        uuid: &str,
        points_mm: &[(f64, f64)],
    ) -> Result<String> {
        let (mut fp, _) = self.find_footprint_instance(reference)?;
        let (anchor, angle) = footprint_frame(&fp);
        let to_board = crate::transform::Xform::Rotate {
            cx_nm: 0,
            cy_nm: 0,
            delta_deg: angle,
        };

        let definition = fp
            .definition
            .as_mut()
            .ok_or_else(|| anyhow::anyhow!("footprint '{}' carries no definition", reference))?;

        for any in definition.items.iter_mut() {
            // Discriminate before decoding. A pad decodes happily as a
            // `BoardGraphicShape`, so this loop was selecting candidates the
            // same way `apply_footprint_fields` did when it destroyed every
            // footprint's artwork (#244).
            //
            // Measured, so as not to overstate it: today the pad cannot
            // actually reach the write. `Pad.id` is tag 1 and
            // `BoardGraphicShape.id` is tag 4, so a pad's KIID does *not* land
            // in `shape.id`, the uuid never matches, and the geometry guard
            // would refuse it anyway. Both of those are accidents of the
            // current schema. The check makes the safety a property of this
            // code instead of of KiCad's field numbering.
            if !crate::builders::any_is(any, "kiapi.board.types.BoardGraphicShape") {
                continue;
            }
            let Ok(mut shape) =
                kiapi::board::types::BoardGraphicShape::decode(any.value.as_slice())
            else {
                continue;
            };
            if shape.id.as_ref().map(|k| k.value.as_str()) != Some(uuid) {
                continue;
            }

            let kind =
                replace_polygon_outline(&mut shape, reference, uuid, points_mm, anchor, &to_board)?;

            *any = pack_any(&shape, "kiapi.board.types.BoardGraphicShape");
            let packed = pack_any(&fp, "kiapi.board.types.FootprintInstance");
            self.update_items(vec![packed])?;
            return Ok(kind.to_string());
        }

        anyhow::bail!(
            "graphic '{}' not found on footprint '{}' — call list_board_footprint_graphics \
             for the UUIDs it does have",
            uuid,
            reference
        )
    }

    /// Replace the defining points of one graphic item inside a placed
    /// footprint — `points` for a polygon, `[start, end]` for a segment,
    /// `[start, mid, end]` for an arc, `[center, point on circle]` for a
    /// circle, the order `list_footprint_graphics` reports — or, with
    /// `points_mm` `None`, remove the item. Footprint-local millimetres, as
    /// for [`Self::set_footprint_graphic_points`].
    ///
    /// KiCad 10 has no per-child update for footprint artwork, so this sends
    /// the whole footprint back, as the polygon edit does; the caller guards
    /// that rebuild. The result is then read back from KiCad: an item whose
    /// points differ, or a removed item KiCad still holds, is an error.
    pub fn edit_footprint_graphic(
        &self,
        reference: &str,
        uuid: &str,
        points_mm: Option<&[(f64, f64)]>,
    ) -> Result<String> {
        let (mut fp, _) = self.find_footprint_instance(reference)?;
        let (anchor, angle) = footprint_frame(&fp);
        let to_board = crate::transform::Xform::Rotate {
            cx_nm: 0,
            cy_nm: 0,
            delta_deg: angle,
        };
        let definition = fp
            .definition
            .as_mut()
            .ok_or_else(|| anyhow::anyhow!("footprint '{}' carries no definition", reference))?;
        let position = definition.items.iter().position(|any| {
            crate::builders::any_is(any, "kiapi.board.types.BoardGraphicShape")
                && kiapi::board::types::BoardGraphicShape::decode(any.value.as_slice())
                    .is_ok_and(|shape| shape.id.as_ref().map(|k| k.value.as_str()) == Some(uuid))
        });
        let Some(position) = position else {
            anyhow::bail!(
                "graphic '{}' not found on footprint '{}' — call list_board_footprint_graphics \
                 for the UUIDs it does have",
                uuid,
                reference
            )
        };
        let mut shape = kiapi::board::types::BoardGraphicShape::decode(
            definition.items[position].value.as_slice(),
        )?;
        let kind = shape
            .shape
            .as_ref()
            .and_then(|s| s.geometry.as_ref())
            .map(geometry_kind)
            .unwrap_or("unknown");
        match points_mm {
            Some(points) => {
                replace_shape_points(&mut shape, reference, uuid, points, anchor, &to_board)?;
                definition.items[position] =
                    pack_any(&shape, "kiapi.board.types.BoardGraphicShape");
            }
            None => {
                definition.items.remove(position);
            }
        }
        let packed = pack_any(&fp, "kiapi.board.types.FootprintInstance");
        self.update_items(vec![packed])?;

        let after = self.list_footprint_graphics(reference)?;
        let found: Vec<_> = after.iter().filter(|g| g.uuid == uuid).collect();
        match (points_mm, found.as_slice()) {
            (None, []) => {}
            (None, _) => anyhow::bail!(
                "KiCad accepted the update but still holds graphic '{uuid}' on '{reference}'"
            ),
            (Some(points), [graphic]) => {
                let want: Vec<_> = if kind == "polygon" {
                    let mut want = points.to_vec();
                    if want.len() > 3 && want.first() == want.last() {
                        want.pop();
                    }
                    want
                } else {
                    points.to_vec()
                };
                let close = graphic.points.len() == want.len()
                    && graphic.points.iter().zip(&want).all(|(have, &(x, y))| {
                        (have.x - x).abs() < 2e-6 && (have.y - y).abs() < 2e-6
                    });
                if !close {
                    anyhow::bail!(
                        "KiCad accepted the update but graphic '{uuid}' on '{reference}' reads \
                         back as {:?}, not the requested points",
                        graphic.points
                    );
                }
            }
            (Some(_), _) => anyhow::bail!(
                "after the update graphic '{uuid}' on '{reference}' is not exactly one item"
            ),
        }
        Ok(kind.to_string())
    }

    /// The placed footprint carrying `reference`, and its index among items.
    fn find_footprint_instance(
        &self,
        reference: &str,
    ) -> Result<(kiapi::board::types::FootprintInstance, usize)> {
        let items = self.get_items(kiapi::common::types::KiCadObjectType::KotPcbFootprint)?;
        for (i, item) in items.iter().enumerate() {
            if let Ok(fp) = kiapi::board::types::FootprintInstance::decode(item.value.as_slice()) {
                let ref_text = fp
                    .reference_field
                    .as_ref()
                    .and_then(|f| f.text.as_ref())
                    .and_then(|bt| bt.text.as_ref())
                    .map(|t| t.text.as_str())
                    .unwrap_or("");
                if ref_text == reference {
                    return Ok((fp, i));
                }
            }
        }
        anyhow::bail!("Footprint '{}' not found", reference)
    }

    /// The 3D models a placed footprint carries, read straight off its
    /// `definition.items`. Used only for readback evidence — `flip_footprint`
    /// never computes or writes a model transform itself; that is native
    /// KiCad's job via `FlipItems`.
    fn footprint_3d_models(
        fp: &kiapi::board::types::FootprintInstance,
    ) -> Result<Vec<crate::types::IpcFootprint3DModel>> {
        let definition = fp
            .definition
            .as_ref()
            .context("footprint readback has no definition, so its 3D models are unknown")?;
        definition
            .items
            .iter()
            .enumerate()
            .filter(|(_, item)| crate::builders::any_is(item, "kiapi.board.types.Footprint3DModel"))
            .map(|(index, item)| {
                let model = kiapi::board::types::Footprint3DModel::decode(item.value.as_slice())
                    .with_context(|| {
                        format!("3D model {index} is not valid Footprint3DModel evidence")
                    })?;
                let vector = |value: Option<kiapi::common::types::Vector3D>, field: &str| {
                    value
                        .map(|value| crate::types::IpcVector3 {
                            x: value.x_nm,
                            y: value.y_nm,
                            z: value.z_nm,
                        })
                        .with_context(|| format!("3D model {index} has no {field} readback"))
                };
                Ok(crate::types::IpcFootprint3DModel {
                    filename: model.filename,
                    offset_mm: vector(model.offset, "offset_mm")?,
                    rotation_degrees: vector(model.rotation, "rotation_degrees")?,
                    scale: vector(model.scale, "scale")?,
                    visible: model.visible,
                    opacity: model.opacity,
                })
            })
            .collect()
    }

    fn footprint_3d_model_message(
        model: &crate::types::IpcFootprint3DModel,
    ) -> kiapi::board::types::Footprint3DModel {
        let vector = |value: crate::types::IpcVector3| kiapi::common::types::Vector3D {
            x_nm: value.x,
            y_nm: value.y,
            z_nm: value.z,
        };
        kiapi::board::types::Footprint3DModel {
            filename: model.filename.clone(),
            scale: Some(vector(model.scale)),
            rotation: Some(vector(model.rotation_degrees)),
            offset: Some(vector(model.offset_mm)),
            visible: model.visible,
            opacity: model.opacity,
        }
    }

    fn find_footprint_instance_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        reference: &str,
    ) -> Result<kiapi::board::types::FootprintInstance> {
        let mut matches = self
            .get_items_in(
                document,
                kiapi::common::types::KiCadObjectType::KotPcbFootprint,
            )?
            .into_iter()
            .filter_map(|item| {
                kiapi::board::types::FootprintInstance::decode(item.value.as_slice()).ok()
            })
            .filter(|footprint| {
                footprint
                    .reference_field
                    .as_ref()
                    .and_then(|field| field.text.as_ref())
                    .and_then(|text| text.text.as_ref())
                    .map(|text| text.text.as_str())
                    == Some(reference)
            })
            .collect::<Vec<_>>();
        match matches.len() {
            0 => Err(FootprintTargetError::Missing {
                reference: reference.to_string(),
            }
            .into()),
            1 => Ok(matches.remove(0)),
            matches => Err(FootprintTargetError::Ambiguous {
                reference: reference.to_string(),
                matches,
            }
            .into()),
        }
    }

    /// Read one exact placed footprint's ordered 3D-model list from live KiCad.
    pub fn footprint_3d_model_snapshot_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        reference: &str,
    ) -> Result<crate::types::IpcFootprint3DModelSnapshot> {
        let footprint = self.find_footprint_instance_in(document, reference)?;
        let kiid = footprint
            .id
            .as_ref()
            .map(|id| id.value.clone())
            .filter(|value| !value.is_empty())
            .with_context(|| format!("footprint '{reference}' has no KIID"))?;
        Ok(crate::types::IpcFootprint3DModelSnapshot {
            reference: reference.to_string(),
            kiid,
            models: Self::footprint_3d_models(&footprint)?,
        })
    }

    /// Edit one exact ordered 3D-model entry by updating the complete parent
    /// footprint in one KiCad undo transaction, then prove the result through
    /// a fresh readback. This method never saves the board.
    pub fn edit_footprint_3d_models_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        reference: &str,
        expected_before: crate::types::IpcFootprint3DModelSnapshot,
        edit: crate::types::IpcFootprint3DModelEdit,
    ) -> Result<crate::types::IpcFootprint3DModelEditOutcome> {
        use crate::types::IpcFootprint3DModelEdit::{Append, Remove, Replace};
        use crate::types::IpcFootprint3DModelEditOutcome::{Applied, Conflict, Uncertain};

        let mut footprint = self.find_footprint_instance_in(document.clone(), reference)?;
        let before = crate::types::IpcFootprint3DModelSnapshot {
            reference: reference.to_string(),
            kiid: footprint
                .id
                .as_ref()
                .map(|id| id.value.clone())
                .filter(|value| !value.is_empty())
                .with_context(|| format!("footprint '{reference}' has no KIID"))?,
            models: Self::footprint_3d_models(&footprint)?,
        };
        if before != expected_before {
            return Ok(Conflict {
                expected: expected_before,
                observed: before,
            });
        }
        let definition = footprint
            .definition
            .as_mut()
            .with_context(|| format!("footprint '{reference}' carries no definition"))?;
        let model_positions = definition
            .items
            .iter()
            .enumerate()
            .filter_map(|(position, item)| {
                crate::builders::any_is(item, "kiapi.board.types.Footprint3DModel")
                    .then_some(position)
            })
            .collect::<Vec<_>>();

        match &edit {
            Append { model } => {
                let insert_at = model_positions
                    .last()
                    .map(|position| position + 1)
                    .unwrap_or(definition.items.len());
                definition.items.insert(
                    insert_at,
                    crate::builders::pack_any(
                        &Self::footprint_3d_model_message(model),
                        "kiapi.board.types.Footprint3DModel",
                    ),
                );
            }
            Replace { index, model } => {
                let position = *model_positions.get(*index).with_context(|| {
                    format!(
                        "3D-model index {index} is out of range for {} entries",
                        model_positions.len()
                    )
                })?;
                definition.items[position] = crate::builders::pack_any(
                    &Self::footprint_3d_model_message(model),
                    "kiapi.board.types.Footprint3DModel",
                );
            }
            Remove { index } => {
                let position = *model_positions.get(*index).with_context(|| {
                    format!(
                        "3D-model index {index} is out of range for {} entries",
                        model_positions.len()
                    )
                })?;
                definition.items.remove(position);
            }
        }

        let expected_models = Self::footprint_3d_models(&footprint)?;
        if expected_models == before.models {
            return Ok(Applied {
                before: before.clone(),
                after: before,
                changed: false,
            });
        }

        let packed = crate::builders::pack_any(&footprint, "kiapi.board.types.FootprintInstance");
        let mutation = self.run_commit("Edit placed footprint 3D models", |client| {
            client.update_items_in(document.clone(), vec![packed])
        });
        let readback = self.footprint_3d_model_snapshot_in(document, reference);

        match (mutation, readback) {
            (Ok(()), Ok(after)) if after.kiid == before.kiid && after.models == expected_models => {
                Ok(Applied {
                    before,
                    after,
                    changed: true,
                })
            }
            (Err(_), Ok(after))
                if after.kiid == before.kiid && after.models == expected_models =>
            {
                Ok(Applied {
                    before,
                    after,
                    changed: true,
                })
            }
            (Err(error), Ok(after)) if after.kiid == before.kiid && after.models == before.models => {
                Err(error).context("KiCad rejected the 3D-model edit; fresh readback confirmed the footprint is unchanged")
            }
            (mutation, readback) => Ok(Uncertain {
                reference: reference.to_string(),
                kiid: before.kiid,
                expected_models,
                observed_models: readback.ok().map(|snapshot| snapshot.models),
                reason: match mutation {
                    Ok(()) => "KiCad accepted the parent-footprint update, but fresh readback did not confirm the requested 3D-model list".to_string(),
                    Err(error) => format!(
                        "the parent-footprint update returned an error and fresh readback did not prove either the old or requested 3D-model list: {error:#}"
                    ),
                },
            }),
        }
    }

    /// Flip a placed footprint to `target_layer` ("F.Cu" or "B.Cu") using
    /// KiCad 10.0.6's native `FlipItems` command, when the board is open live
    /// in KiCad.
    ///
    /// Implements the contract accepted for issue #604:
    ///
    /// * The footprint is resolved by reference to its live KIID first —
    ///   reference is discovery input, KIID is mutation identity, exactly
    ///   like [`Self::move_footprint`].
    /// * Already on the requested layer → a readback-derived no-op; no
    ///   `FlipItems` call is made.
    /// * Otherwise `FlipItems` is sent with `BFD_TOP_BOTTOM` (the same
    ///   Y-coordinate reflection the closed-board file fallback performs)
    ///   inside one KiCad commit/undo transaction. This method never saves.
    /// * The protocol explicitly allows an envelope `IRS_OK` even when zero
    ///   items were flipped, so that status is never treated as proof.
    ///   Success requires exactly one `flipped_items` entry whose status is
    ///   `ISC_OK` and whose returned item is a `FootprintInstance` carrying
    ///   the requested KIID.
    /// * After the mutation, a *fresh* read (never the mutation response)
    ///   independently confirms the target layer, identity, and the
    ///   footprint's 3D-model state.
    /// * `AS_UNHANDLED`/`AS_UNIMPLEMENTED` is authoritative evidence that
    ///   this KiCad build predates native `FlipItems`, never inferred from a
    ///   version string.
    pub fn flip_footprint(
        &self,
        reference: &str,
        target_layer: &str,
    ) -> Result<crate::types::IpcFlipOutcome> {
        use crate::types::IpcFlipOutcome;

        let target_board_layer = crate::builders::layer_from_name(target_layer);
        let (fp, _) = self.find_footprint_instance(reference)?;
        let kiid = fp
            .id
            .as_ref()
            .map(|id| id.value.clone())
            .filter(|value| !value.is_empty())
            .with_context(|| format!("footprint '{reference}' has no KIID to flip"))?;
        let previous_layer = layer_enum_to_name(fp.layer).to_string();

        if fp.layer == target_board_layer as i32 {
            return Ok(IpcFlipOutcome::Flipped {
                reference: reference.to_string(),
                kiid,
                previous_layer: previous_layer.clone(),
                layer: previous_layer,
                already_on_layer: true,
                models: Self::footprint_3d_models(&fp)?,
            });
        }

        let flip_kiid = kiid.clone();
        let commit_result = self.run_commit("Flip footprint", move |client| {
            let doc = client.get_board_document()?;
            let header = header_for(doc);
            let cmd = kiapi::board::commands::FlipItems {
                header: Some(header),
                items: vec![kiapi::common::types::Kiid {
                    value: flip_kiid.clone(),
                }],
                direction: kiapi::board::commands::BoardFlipDirection::BfdTopBottom as i32,
            };
            let response_any = client.send_command(&cmd, "kiapi.board.commands.FlipItems")?;
            let response: kiapi::board::commands::FlipItemsResponse =
                unpack_required(response_any, "FlipItems")?;

            // The 10.0.6 protocol explicitly permits IRS_OK with zero flipped
            // items (board_commands.proto, FlipItemsResponse.status doc
            // comment) — envelope success is never, by itself, proof.
            if response.flipped_items.len() != 1 {
                anyhow::bail!(
                    "KiCad returned {} flip results for 1 requested item",
                    response.flipped_items.len()
                );
            }
            let result = &response.flipped_items[0];
            let status = result
                .status
                .as_ref()
                .context("KiCad returned a flip result without an item status")?;
            if status.code() != kiapi::common::commands::ItemStatusCode::IscOk {
                anyhow::bail!(
                    "KiCad footprint flip failed: {} ({})",
                    status.error_message,
                    status.code().as_str_name()
                );
            }
            let item_any = result
                .item
                .as_ref()
                .context("KiCad returned an ISC_OK flip result without an item")?;
            if !crate::builders::any_is(item_any, "kiapi.board.types.FootprintInstance") {
                anyhow::bail!(
                    "KiCad returned a flip result of unexpected type '{}'",
                    crate::builders::any_type_name(item_any)
                );
            }
            let flipped =
                kiapi::board::types::FootprintInstance::decode(item_any.value.as_slice())
                    .context("KiCad returned an unreadable flipped footprint")?;
            let returned_kiid = flipped.id.as_ref().map(|k| k.value.as_str()).unwrap_or("");
            if returned_kiid != flip_kiid {
                anyhow::bail!(
                    "KiCad flipped item '{returned_kiid}' does not match requested KIID '{flip_kiid}'"
                );
            }
            Ok(())
        });

        if let Err(error) = commit_result {
            if let Some(status) = ApiStatusError::from_error(&error) {
                if status.is_unsupported() {
                    let kicad_version = self.get_kicad_version().ok();
                    return Ok(IpcFlipOutcome::Unsupported { kicad_version });
                }
            }
            return Err(error);
        }

        // Fresh readback — never the mutation response — is the only
        // evidence that counts for the final layer, identity and 3D-model
        // state (accepted #604 contract).
        let (readback_fp, _) = match self.find_footprint_instance(reference) {
            Ok(found) => found,
            Err(error) => {
                return Ok(IpcFlipOutcome::Uncertain {
                    reference: reference.to_string(),
                    kiid,
                    requested_layer: target_layer.to_string(),
                    reason: format!(
                        "post-flip readback could not resolve the footprint: {error:#}"
                    ),
                });
            }
        };
        let readback_kiid = readback_fp
            .id
            .as_ref()
            .map(|id| id.value.as_str())
            .unwrap_or("");
        if readback_kiid != kiid {
            return Ok(IpcFlipOutcome::Uncertain {
                reference: reference.to_string(),
                kiid,
                requested_layer: target_layer.to_string(),
                reason: format!(
                    "post-flip readback KIID '{readback_kiid}' does not match requested KIID"
                ),
            });
        }
        if readback_fp.layer != target_board_layer as i32 {
            return Ok(IpcFlipOutcome::Uncertain {
                reference: reference.to_string(),
                kiid,
                requested_layer: target_layer.to_string(),
                reason: format!(
                    "post-flip readback reports layer '{}', not the requested '{target_layer}'",
                    layer_enum_to_name(readback_fp.layer)
                ),
            });
        }

        let models = match Self::footprint_3d_models(&readback_fp) {
            Ok(models) => models,
            Err(error) => {
                return Ok(IpcFlipOutcome::Uncertain {
                    reference: reference.to_string(),
                    kiid,
                    requested_layer: target_layer.to_string(),
                    reason: format!(
                        "post-flip readback could not establish 3D-model state: {error:#}"
                    ),
                });
            }
        };

        Ok(IpcFlipOutcome::Flipped {
            reference: reference.to_string(),
            kiid,
            previous_layer,
            layer: layer_enum_to_name(readback_fp.layer).to_string(),
            already_on_layer: false,
            models,
        })
    }

    /// Rotate a footprint to a new angle.
    pub fn rotate_footprint(&self, reference: &str, angle: f64) -> Result<()> {
        let items = self.get_items(kiapi::common::types::KiCadObjectType::KotPcbFootprint)?;
        for item in &items {
            if let Ok(mut fp) =
                kiapi::board::types::FootprintInstance::decode(item.value.as_slice())
            {
                let ref_text = fp
                    .reference_field
                    .as_ref()
                    .and_then(|f| f.text.as_ref())
                    .and_then(|bt| bt.text.as_ref())
                    .map(|t| t.text.as_str())
                    .unwrap_or("");
                if ref_text == reference {
                    let old_deg = fp
                        .orientation
                        .as_ref()
                        .map(|a| a.value_degrees)
                        .unwrap_or(0.0);
                    fp.orientation = Some(kiapi::common::types::Angle {
                        value_degrees: angle,
                    });
                    // Children are carried in absolute board coordinates and
                    // angles; rotate them around the anchor like KiCAD's
                    // FOOTPRINT::SetOrientation does natively (issue #23).
                    let anchor = fp.position.unwrap_or_default();
                    crate::transform::transform_footprint_children(
                        &mut fp,
                        &crate::transform::Xform::Rotate {
                            cx_nm: anchor.x_nm,
                            cy_nm: anchor.y_nm,
                            delta_deg: angle - old_deg,
                        },
                    )?;
                    let any = crate::builders::pack_any(&fp, "kiapi.board.types.FootprintInstance");
                    self.update_items(vec![any])?;
                    return Ok(());
                }
            }
        }
        anyhow::bail!("Footprint '{}' not found", reference)
    }

    /// Set the complete placement of several footprints in one KiCad undo
    /// transaction and one `UpdateItems` request.
    ///
    /// KiCad serializes footprint children in absolute board coordinates, so
    /// every child must receive the same rigid transform as its parent. Doing
    /// that from one board snapshot also avoids the transient state and the
    /// two IPC round trips produced by a separate move followed by a rotate.
    /// Returns the placements as the board holds them after the commit —
    /// read back from KiCad, never echoed from the request (the #294/#232
    /// standard). KiCad may normalize what it stores (angles in particular),
    /// so the response has to come from the result.
    pub fn set_footprint_placements(
        &self,
        placements: &[IpcFootprintPlacement],
    ) -> Result<Vec<IpcFootprintPlacement>> {
        if placements.is_empty() {
            return Ok(Vec::new());
        }

        let mut requested = std::collections::HashSet::new();
        for placement in placements {
            if !requested.insert(placement.reference.as_str()) {
                anyhow::bail!(
                    "placement request contains duplicate footprint reference '{}'",
                    placement.reference
                );
            }
        }

        self.run_commit("Set component placements", |client| {
            let items = client.get_items(kiapi::common::types::KiCadObjectType::KotPcbFootprint)?;
            let mut matched = std::collections::HashSet::new();
            let mut updates = Vec::with_capacity(placements.len());

            for item in items {
                if !crate::builders::any_is(&item, "kiapi.board.types.FootprintInstance") {
                    continue;
                }
                let mut footprint =
                    kiapi::board::types::FootprintInstance::decode(item.value.as_slice())?;
                let reference = footprint
                    .reference_field
                    .as_ref()
                    .and_then(|field| field.text.as_ref())
                    .and_then(|text| text.text.as_ref())
                    .map(|text| text.text.as_str())
                    .unwrap_or("");
                let Some(target) = placements
                    .iter()
                    .find(|placement| placement.reference == reference)
                else {
                    continue;
                };
                if !matched.insert(reference.to_string()) {
                    anyhow::bail!(
                        "footprint reference '{}' appears more than once on the board",
                        reference
                    );
                }

                let old_position = footprint.position.unwrap_or_default();
                let old_rotation = footprint
                    .orientation
                    .as_ref()
                    .map(|angle| angle.value_degrees)
                    .unwrap_or(0.0);
                let rotation_delta = target.rotation - old_rotation;
                if rotation_delta != 0.0 {
                    crate::transform::transform_footprint_children(
                        &mut footprint,
                        &crate::transform::Xform::Rotate {
                            cx_nm: old_position.x_nm,
                            cy_nm: old_position.y_nm,
                            delta_deg: rotation_delta,
                        },
                    )?;
                }

                let new_position = crate::builders::vec2(target.x, target.y);
                let dx_nm = new_position.x_nm - old_position.x_nm;
                let dy_nm = new_position.y_nm - old_position.y_nm;
                if dx_nm != 0 || dy_nm != 0 {
                    crate::transform::transform_footprint_children(
                        &mut footprint,
                        &crate::transform::Xform::Translate { dx_nm, dy_nm },
                    )?;
                }
                footprint.position = Some(new_position);
                footprint.orientation = Some(kiapi::common::types::Angle {
                    value_degrees: target.rotation,
                });
                updates.push(crate::builders::pack_any(
                    &footprint,
                    "kiapi.board.types.FootprintInstance",
                ));
            }

            let missing: Vec<_> = placements
                .iter()
                .filter(|placement| !matched.contains(&placement.reference))
                .map(|placement| placement.reference.as_str())
                .collect();
            if !missing.is_empty() {
                anyhow::bail!(
                    "footprint{} {} not found on board",
                    if missing.len() == 1 { "" } else { "s" },
                    missing.join(", ")
                );
            }

            client.update_items(updates)
        })?;

        // Post-commit read-back: report what the board holds, in request order.
        let items = self.get_items(kiapi::common::types::KiCadObjectType::KotPcbFootprint)?;
        let mut held = std::collections::HashMap::new();
        for item in &items {
            if !crate::builders::any_is(item, "kiapi.board.types.FootprintInstance") {
                continue;
            }
            let footprint = kiapi::board::types::FootprintInstance::decode(item.value.as_slice())?;
            let reference = footprint
                .reference_field
                .as_ref()
                .and_then(|field| field.text.as_ref())
                .and_then(|text| text.text.as_ref())
                .map(|text| text.text.clone())
                .unwrap_or_default();
            let position = footprint.position.unwrap_or_default();
            held.insert(
                reference.clone(),
                IpcFootprintPlacement {
                    reference,
                    x: nm_to_mm(position.x_nm),
                    y: nm_to_mm(position.y_nm),
                    rotation: footprint
                        .orientation
                        .as_ref()
                        .map(|angle| angle.value_degrees)
                        .unwrap_or(0.0),
                },
            );
        }
        placements
            .iter()
            .map(|placement| {
                held.remove(&placement.reference).with_context(|| {
                    format!(
                        "footprint '{}' was updated but is missing from the post-commit read-back",
                        placement.reference
                    )
                })
            })
            .collect()
    }

    /// Update the visible value field of an existing footprint.
    pub fn set_footprint_value(&self, reference: &str, value: &str) -> Result<()> {
        let items = self.get_items(kiapi::common::types::KiCadObjectType::KotPcbFootprint)?;
        for item in items {
            if let Ok(mut footprint) =
                kiapi::board::types::FootprintInstance::decode(item.value.as_slice())
            {
                let current_reference = footprint
                    .reference_field
                    .as_ref()
                    .and_then(|field| field.text.as_ref())
                    .and_then(|board_text| board_text.text.as_ref())
                    .map(|text| text.text.as_str())
                    .unwrap_or("");
                if current_reference != reference {
                    continue;
                }
                if let Some(text) = footprint
                    .value_field
                    .as_mut()
                    .and_then(|field| field.text.as_mut())
                    .and_then(|board_text| board_text.text.as_mut())
                {
                    text.text = value.to_string();
                } else {
                    anyhow::bail!("Footprint '{reference}' has no editable value field");
                }
                if let Some(text) = footprint
                    .definition
                    .as_mut()
                    .and_then(|definition| definition.value_field.as_mut())
                    .and_then(|field| field.text.as_mut())
                    .and_then(|board_text| board_text.text.as_mut())
                {
                    text.text = value.to_string();
                }
                let any =
                    crate::builders::pack_any(&footprint, "kiapi.board.types.FootprintInstance");
                self.update_items(vec![any])?;
                return Ok(());
            }
        }
        anyhow::bail!("Footprint '{reference}' not found")
    }

    /// Change only one uniquely numbered pad's thermal-spoke angle.
    /// Dry runs return the existing angle; apply refuses a stale expected angle.
    pub fn set_pad_thermal_angle(
        &self,
        reference: &str,
        number: &str,
        angle: f64,
        dry_run: bool,
        expected: Option<f64>,
    ) -> Result<serde_json::Value> {
        let (mut fp, _) = self.find_footprint_instance(reference)?;
        let before = replace_pad_thermal_angle(&mut fp, number, angle)?;
        if !dry_run {
            let expected = expected.context("apply requires expected_angle from a dry run")?;
            if before != expected {
                anyhow::bail!("pad thermal angle changed: expected {expected}, found {before}");
            }
            self.update_items(vec![pack_any(&fp, "kiapi.board.types.FootprintInstance")])?;
            let (mut readback, _) = self.find_footprint_instance(reference)?;
            let observed = replace_pad_thermal_angle(&mut readback, number, angle)?;
            if observed != angle {
                anyhow::bail!("thermal angle readback failed: requested {angle}, found {observed}");
            }
        }
        Ok(
            serde_json::json!({"reference":reference,"pad_number":number,
            "before_angle":before,"angle":angle,"dry_run":dry_run,
            "scope":"placed_pad_only"}),
        )
    }

    /// Delete a footprint by reference.
    pub fn delete_footprint(&self, reference: &str) -> Result<()> {
        let kiid = self.find_footprint_kiid(reference)?;
        self.delete_items(vec![kiid])?;
        // KiCad returns no per-item deletion results (#116), so the response
        // alone cannot distinguish "deleted" from "silently skipped". Ask the
        // board instead — reporting success without evidence is the failure
        // mode #99 was closed to eliminate.
        match self.find_footprint_kiid(reference) {
            Err(_) => Ok(()),
            Ok(_) => anyhow::bail!(
                "KiCad reported no error but footprint '{reference}' is still on the board"
            ),
        }
    }

    /// Build a typed footprint item suitable for [`Self::create_items`].
    ///
    /// Children (pads and graphics) are emitted in ABSOLUTE board
    /// coordinates: KiCAD serializes `FootprintInstance` children that way
    /// and re-creates them verbatim (issue #23 — see the `transform` module
    /// docs), so every footprint-local point is rotated and translated here.
    ///
    /// An associated function rather than a method: it is pure construction,
    /// and callers that never dial KiCAD (library-side planning) must not
    /// need a client to reach it.
    #[allow(clippy::too_many_arguments)]
    pub fn build_footprint_item(
        lib_id: &str,
        reference: &str,
        value: &str,
        pads: &[IpcPadDefinition],
        graphics: &[IpcGraphicDefinition],
        fields: &IpcFieldPlacement,
        x: f64,
        y: f64,
        rotation: f64,
        layer: &str,
    ) -> Result<prost_types::Any> {
        let (library_nickname, entry_name) = lib_id
            .split_once(':')
            .context("footprint identifier must use Library:Footprint syntax")?;
        anyhow::ensure!(
            x.is_finite() && y.is_finite() && rotation.is_finite(),
            "footprint '{lib_id}' has a non-finite placement or rotation"
        );

        // Refuse an unrepresentable layer here, before a single child is built.
        //
        // KiCAD 10.0.5 does not validate the scalar layer field on an incoming
        // item: it indexes its layer bitset with whatever value arrives, so a
        // `BL_UNDEFINED` is answered with an access violation that kills the
        // process and takes the user's unsaved board with it (#237). There is
        // no error to catch downstream — the transport just times out — so the
        // check has to happen while a refusal is still possible.
        crate::builders::try_layer_from_name(layer)
            .with_context(|| format!("footprint '{lib_id}' cannot be placed"))?;
        for pad in pads {
            for name in &pad.layers {
                // `*.Cu`/`*.Mask`/`*.Paste` are KiCAD's own wildcards, expanded
                // below rather than mapped.
                if name.starts_with("*.") {
                    continue;
                }
                crate::builders::try_layer_from_name(name).with_context(|| {
                    format!("footprint '{lib_id}' pad '{}' cannot be placed", pad.number)
                })?;
            }
            // Refuse a shape this builder cannot reproduce instead of sending
            // a rectangle in its place, and hold a custom pad to having its
            // primitives (and only a custom pad to having them).
            pad_stack_shape(&pad.shape).with_context(|| {
                format!("footprint '{lib_id}' pad '{}' cannot be placed", pad.number)
            })?;
            match (&pad.custom, pad.shape.as_str()) {
                (Some(custom), "custom") => {
                    anyhow::ensure!(pad.x.is_finite() && pad.y.is_finite() && pad.rotation.is_finite(),
                        "footprint '{lib_id}' custom pad '{}' has a non-finite position or rotation", pad.number);
                    anyhow::ensure!(
                        pad.size_x.is_finite()
                            && pad.size_y.is_finite()
                            && pad.size_x > 0.0
                            && pad.size_y > 0.0,
                        "footprint '{lib_id}' custom pad '{}' has an invalid anchor size {} x {}",
                        pad.number,
                        pad.size_x,
                        pad.size_y
                    );
                    custom.validate().with_context(|| {
                        format!(
                            "footprint '{lib_id}' custom pad '{}' cannot be placed",
                            pad.number
                        )
                    })?;
                }
                (None, "custom") => anyhow::bail!(
                    "footprint '{lib_id}' custom pad '{}' has no primitives to place",
                    pad.number
                ),
                (Some(_), shape) => anyhow::bail!(
                    "footprint '{lib_id}' pad '{}' is '{shape}' but carries custom primitives",
                    pad.number
                ),
                (None, _) => {}
            }
            pad.thermal.to_proto().with_context(|| {
                format!(
                    "footprint '{lib_id}' pad '{}' has thermal settings that cannot be placed",
                    pad.number
                )
            })?;
            pad.margins.validate().with_context(|| {
                format!(
                    "footprint '{lib_id}' pad '{}' has mask or paste margins that cannot be placed",
                    pad.number
                )
            })?;
        }
        for graphic in graphics {
            crate::builders::try_layer_from_name(graphic.layer()).with_context(|| {
                format!(
                    "footprint '{lib_id}' has a {} this build cannot place",
                    graphic.kind()
                )
            })?;
        }

        let text_field = |name: &str, text: &str, local: (f64, f64, f64), visible: bool| {
            // Field text positions come footprint-local from the library and
            // are transformed exactly like pads, so the placed part keeps the
            // library's text layout instead of a synthesized offset that can
            // sit on the part's own silkscreen.
            let (fx, fy, frot) = local;
            let (bx, by) = konnect_sexp::geometry::transform_pad(fx, fy, x, y, rotation);
            kiapi::board::types::Field {
                id: None,
                name: name.to_string(),
                text: Some(kiapi::board::types::BoardText {
                    id: None,
                    text: Some(kiapi::common::types::Text {
                        position: Some(crate::builders::vec2(bx, by)),
                        attributes: Some(kiapi::common::types::TextAttributes {
                            size: Some(crate::builders::vec2(1.0, 1.0)),
                            angle: Some(kiapi::common::types::Angle {
                                value_degrees: readable_text_angle(rotation + frot),
                            }),
                            ..Default::default()
                        }),
                        text: text.to_string(),
                        hyperlink: String::new(),
                    }),
                    layer: crate::builders::layer_from_name(if layer == "B.Cu" {
                        "B.SilkS"
                    } else {
                        "F.SilkS"
                    }) as i32,
                    knockout: false,
                    locked: kiapi::common::types::LockedState::LsUnlocked as i32,
                    parent: None,
                }),
                visible,
            }
        };
        let reference_field = text_field(
            "Reference",
            reference,
            fields.reference_at.unwrap_or((0.0, -1.0, 0.0)),
            true,
        );
        let value_field = text_field(
            "Value",
            value,
            fields.value_at.unwrap_or((0.0, 1.0, 0.0)),
            false,
        );
        let mut child_items: Vec<prost_types::Any> = pads
            .iter()
            .map(|pad| {
                // Canonical KiCAD footprint-local → board transform; see
                // konnect_sexp::geometry::transform_pad for why the sin terms
                // are not the textbook rotation matrix (Y axis points down).
                let (board_x, board_y) =
                    konnect_sexp::geometry::transform_pad(pad.x, pad.y, x, y, rotation);
                let mut layers = Vec::new();
                for name in &pad.layers {
                    match name.as_str() {
                        "*.Cu" => layers.extend(3..=34),
                        "*.Mask" => layers.extend([
                            kiapi::board::types::BoardLayer::BlFMask as i32,
                            kiapi::board::types::BoardLayer::BlBMask as i32,
                        ]),
                        "*.Paste" => layers.extend([
                            kiapi::board::types::BoardLayer::BlFPaste as i32,
                            kiapi::board::types::BoardLayer::BlBPaste as i32,
                        ]),
                        name => layers.push(crate::builders::layer_from_name(name) as i32),
                    }
                }
                layers
                    .retain(|layer| *layer != kiapi::board::types::BoardLayer::BlUndefined as i32);
                layers.sort_unstable();
                layers.dedup();

                // Validated above, before any child was built.
                let shape = pad_stack_shape(&pad.shape)
                    .expect("pad shapes are validated before children are built");
                // A custom pad's anchor is its own ordinary shape, and its
                // primitives go out pad-local: KiCad applies the pad position
                // and angle to them, so transforming them here as well would
                // move and rotate the copper twice.
                let (custom_anchor_shape, custom_shapes) = match &pad.custom {
                    Some(custom) => (
                        match custom.anchor {
                            crate::IpcCustomPadAnchor::Circle => {
                                kiapi::board::types::PadStackShape::PssCircle
                            }
                            crate::IpcCustomPadAnchor::Rect => {
                                kiapi::board::types::PadStackShape::PssRectangle
                            }
                        },
                        custom
                            .primitives
                            .iter()
                            .map(crate::builders::pad_primitive)
                            .collect(),
                    ),
                    None => (shape, Vec::new()),
                };
                // Always F_Cu: it is KiCad's ALL_LAYERS sentinel for a
                // PST_NORMAL stack, not a statement about which side the pad
                // is on (that is `layers`). PADSTACK::unpackCopperLayer
                // rejects any other value while the mode is NORMAL, failing
                // the whole deserialization — see #117.
                let copper = kiapi::board::types::PadStackLayer {
                    layer: kiapi::board::types::BoardLayer::BlFCu as i32,
                    shape: shape as i32,
                    size: Some(crate::builders::vec2(pad.size_x, pad.size_y)),
                    corner_rounding_ratio: pad.roundrect_ratio,
                    custom_shapes,
                    custom_anchor_shape: custom_anchor_shape as i32,
                    offset: Some(crate::builders::vec2(0.0, 0.0)),
                    ..Default::default()
                };
                let drill = pad
                    .drill_x
                    .map(|drill_x| kiapi::board::types::DrillProperties {
                        start_layer: kiapi::board::types::BoardLayer::BlFCu as i32,
                        end_layer: kiapi::board::types::BoardLayer::BlBCu as i32,
                        diameter: Some(crate::builders::vec2(
                            drill_x,
                            pad.drill_y.unwrap_or(drill_x),
                        )),
                        shape: if pad.drill_oval {
                            kiapi::board::types::DrillShape::DsOblong as i32
                        } else {
                            kiapi::board::types::DrillShape::DsCircle as i32
                        },
                        ..Default::default()
                    });
                let stack = kiapi::board::types::PadStack {
                    r#type: kiapi::board::types::PadStackType::PstNormal as i32,
                    layers,
                    drill,
                    unconnected_layer_removal: kiapi::board::types::UnconnectedLayerRemoval::UlrKeep
                        as i32,
                    copper_layers: vec![copper],
                    angle: Some(kiapi::common::types::Angle {
                        value_degrees: rotation + pad.rotation,
                    }),
                    // The pad-stack field, not `PadStackLayer.zone_settings`,
                    // which the protocol reserves for future per-layer use.
                    // Thermal spokes go with it whenever the definition has
                    // any, the angle always among them (validated above): a
                    // footprint file's pad always holds one, while a stack
                    // sent without spokes would get KiCad's API default for
                    // the shape, which differs for a rect-anchored custom pad.
                    zone_settings: {
                        let thermal_spokes = pad
                            .thermal
                            .to_proto()
                            .expect("thermal settings are validated before children are built");
                        (pad.zone_connection.is_some() || thermal_spokes.is_some()).then(|| {
                            kiapi::board::types::ZoneConnectionSettings {
                                zone_connection: pad
                                    .zone_connection
                                    .unwrap_or(crate::IpcPadZoneConnection::Inherited)
                                    .to_proto()
                                    as i32,
                                thermal_spokes,
                            }
                        })
                    },
                    // KiCad holds one mask and one paste margin per pad, so
                    // the same overrides go to both outer sides.
                    front_outer_layers: pad.margins.to_outer_layer(),
                    back_outer_layers: pad.margins.to_outer_layer(),
                    ..Default::default()
                };
                let pad_type = match pad.pad_type.as_str() {
                    "thru_hole" => kiapi::board::types::PadType::PtPth,
                    "np_thru_hole" => kiapi::board::types::PadType::PtNpth,
                    "connect" => kiapi::board::types::PadType::PtEdgeConnector,
                    _ => kiapi::board::types::PadType::PtSmd,
                };
                let item = kiapi::board::types::Pad {
                    number: pad.number.clone(),
                    r#type: pad_type as i32,
                    pad_stack: Some(stack),
                    position: Some(crate::builders::vec2(board_x, board_y)),
                    locked: kiapi::common::types::LockedState::LsUnlocked as i32,
                    copper_clearance_override: pad.margins.clearance_proto(),
                    ..Default::default()
                };
                crate::builders::pack_any(&item, "kiapi.board.types.Pad")
            })
            .collect();
        child_items.extend(
            graphics
                .iter()
                .map(|graphic| build_graphic_child(graphic, x, y, rotation)),
        );
        let definition = kiapi::board::types::Footprint {
            id: Some(kiapi::common::types::LibraryIdentifier {
                library_nickname: library_nickname.to_string(),
                entry_name: entry_name.to_string(),
            }),
            reference_field: Some(reference_field.clone()),
            value_field: Some(value_field.clone()),
            items: child_items,
            ..Default::default()
        };
        let footprint = kiapi::board::types::FootprintInstance {
            position: Some(crate::builders::vec2(x, y)),
            orientation: Some(kiapi::common::types::Angle {
                value_degrees: rotation,
            }),
            layer: crate::builders::layer_from_name(layer) as i32,
            locked: kiapi::common::types::LockedState::LsUnlocked as i32,
            definition: Some(definition),
            reference_field: Some(reference_field),
            value_field: Some(value_field),
            ..Default::default()
        };
        Ok(crate::builders::pack_any(
            &footprint,
            "kiapi.board.types.FootprintInstance",
        ))
    }

    /// Place and verify a footprint instance through the typed KiCad API.
    #[allow(clippy::too_many_arguments)]
    pub fn place_footprint(
        &self,
        board: &Path,
        lib_id: &str,
        reference: &str,
        value: &str,
        pads: &[IpcPadDefinition],
        graphics: &[IpcGraphicDefinition],
        fields: &IpcFieldPlacement,
        x: f64,
        y: f64,
        rotation: f64,
        layer: &str,
    ) -> Result<IpcFootprint> {
        let item = Self::build_footprint_item(
            lib_id, reference, value, pads, graphics, fields, x, y, rotation, layer,
        )?;
        self.place_footprint_item(board, reference, item)
    }

    /// Place one fully built `FootprintInstance` (normally from
    /// [`Self::build_footprint_item`], possibly given more of its library's
    /// data by the caller) and read it back by reference.
    ///
    /// `reference` must be the reference the item carries: it is what the
    /// duplicate check refuses and the readback finds.
    pub fn place_footprint_item(
        &self,
        board: &Path,
        reference: &str,
        item: prost_types::Any,
    ) -> Result<IpcFootprint> {
        anyhow::ensure!(
            crate::builders::any_is(&item, "kiapi.board.types.FootprintInstance"),
            "only a footprint instance can be placed, not a {}",
            item.type_url
        );
        let carried = kiapi::board::types::FootprintInstance::decode(item.value.as_slice())
            .context("the footprint item to place is unreadable")?
            .reference_field
            .and_then(|field| field.text)
            .and_then(|text| text.text)
            .map(|text| text.text)
            .unwrap_or_default();
        anyhow::ensure!(
            carried == reference,
            "the footprint item carries reference '{carried}', not '{reference}'"
        );
        // Target the document matching `board`, not whichever board is first
        // in KiCad's open list — with several boards open, first-document
        // targeting mutates the wrong one (caught in live verification).
        let document = self.find_open_board(board)?;
        if self
            .list_footprints_in(document.clone())?
            .iter()
            .any(|footprint| footprint.reference == reference)
        {
            anyhow::bail!("footprint reference '{reference}' already exists on the board");
        }
        self.create_footprints_in(document.clone(), vec![item])?;
        let footprints = self.list_footprints_in(document)?;
        footprints
            .iter()
            .find(|footprint| footprint.reference == reference)
            .cloned()
            .with_context(|| {
                let references = footprints
                    .iter()
                    .map(|footprint| footprint.reference.as_str())
                    .collect::<Vec<_>>()
                    .join(", ");
                format!(
                    "KiCad created the footprint but reference '{reference}' was not found (board references: {references})"
                )
            })
    }

    /// [`Self::create_footprints_in`] on the bound board.
    pub fn create_footprints(&self, items: Vec<prost_types::Any>) -> Result<()> {
        self.create_footprints_in(self.get_board_document()?, items)
    }

    /// `CreateItems` for footprints that may own zones.
    ///
    /// A footprint's rule areas travel as items of its definition. Two things
    /// about them need the board:
    ///
    /// * A library zone can name layers this board does not have (`*.Cu`, or
    ///   inner layers on a two-layer board). KiCad's own placement keeps only
    ///   the board's layers (pcbnew 10.0.7 holds `F.Cu B.Cu In1.Cu In2.Cu` for
    ///   a `*.Cu` keepout on a four-layer board), so each zone is cut down to
    ///   the enabled layers here, and one left with no layer refuses the whole
    ///   request before anything is sent.
    /// * The footprints KiCad echoes back must hold as many zones as were
    ///   sent. A shortfall is reported, never passed over.
    ///
    /// Items that carry no zone cost nothing extra: the enabled layers are
    /// only asked for when a zone is present.
    pub fn create_footprints_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        mut items: Vec<prost_types::Any>,
    ) -> Result<()> {
        let sent = footprint_zone_count(&items)?;
        if sent == 0 {
            return self.create_items_in(document, items);
        }
        let enabled = self
            .get_enabled_layers_in(document.clone())?
            .layers
            .iter()
            .map(|layer| layer.id)
            .collect::<std::collections::BTreeSet<_>>();
        for item in &mut items {
            fit_footprint_zone_layers(item, &enabled)?;
        }
        let created = self.create_items_in_returning(document, items)?;
        let held = footprint_zone_count(&created)?;
        anyhow::ensure!(
            held == sent,
            "KiCad created the footprints with {held} of their {sent} zones; the board now holds \
             footprints without all of their library's rule areas"
        );
        Ok(())
    }

    /// Measure every item of an exact open board (#688).
    ///
    /// KiCad answers `GetBoundingBox` only for the KIIDs a request names: an
    /// empty list returns no boxes on every board (measured on KiCad 10.0.5),
    /// which is how this read used to report an empty board for all of them.
    /// So each class of board item is listed with `GetItems`, one class per
    /// request, and every KIID is measured in one `BBM_ITEM_ONLY` request
    /// through [`Self::get_item_boxes_in`], which requires exactly one box
    /// back for each.
    ///
    /// A class KiCad declines to list (`AS_BAD_REQUEST`) is named in
    /// `unavailable` with KiCad's answer instead of vanishing from the read.
    /// KiCad 10.0.5 declines tables and generators. Both are asked for on every
    /// read: the bundled protocol has no message for either, so a KiCad that
    /// does list them is reported too, with how many it listed. Any other
    /// failure still fails the read.
    ///
    /// `BBM_ITEM_ONLY` leaves a footprint's text out of its box: board extents
    /// mean board geometry, and footprint text can sit tens of millimetres off
    /// a real board.
    ///
    /// KiCad 10.0.5 can list a KIID more than once (zones it generates on load
    /// share them). Each KIID is measured once, and the response says how many
    /// were shared rather than failing the read.
    pub fn get_board_bounds_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<IpcBoardBounds> {
        use kiapi::board::types as board;
        use kiapi::common::types::KiCadObjectType as Kind;

        fn kiid<M: Message + Default>(
            item: &prost_types::Any,
            id: impl Fn(&M) -> Option<&kiapi::common::types::Kiid>,
        ) -> Result<String> {
            let message = M::decode(item.value.as_slice())
                .with_context(|| format!("KiCad sent an unreadable {}", item.type_url))?;
            id(&message)
                .map(|id| id.value.clone())
                .filter(|id| !id.is_empty())
                .with_context(|| format!("KiCad sent a {} without a KIID", item.type_url))
        }

        // (GetItems class, the message KiCad answers with, the response key)
        const CLASSES: [(Kind, &str, &str); 11] = [
            (
                Kind::KotPcbFootprint,
                "kiapi.board.types.FootprintInstance",
                "footprints",
            ),
            (
                Kind::KotPcbShape,
                "kiapi.board.types.BoardGraphicShape",
                "shapes",
            ),
            (Kind::KotPcbText, "kiapi.board.types.BoardText", "text"),
            (
                Kind::KotPcbTextbox,
                "kiapi.board.types.BoardTextBox",
                "text_boxes",
            ),
            (Kind::KotPcbTrace, "kiapi.board.types.Track", "tracks"),
            (Kind::KotPcbArc, "kiapi.board.types.Arc", "arcs"),
            (Kind::KotPcbVia, "kiapi.board.types.Via", "vias"),
            (Kind::KotPcbZone, "kiapi.board.types.Zone", "zones"),
            (
                Kind::KotPcbDimension,
                "kiapi.board.types.Dimension",
                "dimensions",
            ),
            (Kind::KotPcbBarcode, "kiapi.board.types.Barcode", "barcodes"),
            (
                Kind::KotPcbReferenceImage,
                "kiapi.board.types.ReferenceImage",
                "reference_images",
            ),
        ];

        // Classes the bundled protocol has no item message for. A table's or a
        // generator's own box can reach past anything listed above: on the
        // Jetson demo, 164 of 167 tuning patterns extend up to 3.99 mm beyond
        // their member tracks.
        const UNREADABLE: [(Kind, &str); 2] = [
            (Kind::KotPcbTable, "tables"),
            (Kind::KotPcbGenerator, "generators"),
        ];

        let mut ids = Vec::new();
        let mut seen = BTreeSet::new();
        let mut measured = std::collections::BTreeMap::new();
        let mut shared_kiid_count = 0;
        let mut unavailable = Vec::new();
        for (kind, message, key) in CLASSES {
            let items = match self.list_class_in(document.clone(), kind, key)? {
                Listed::Items(items) => items,
                Listed::Refused(reason) => {
                    unavailable.push(IpcUnavailableItemClass {
                        class: key.to_string(),
                        reason,
                    });
                    continue;
                }
            };
            for item in &items {
                anyhow::ensure!(
                    crate::builders::any_is(item, message),
                    "KiCad answered a request for {key} with a {}",
                    item.type_url
                );
                let id = match kind {
                    Kind::KotPcbFootprint => {
                        kiid::<board::FootprintInstance>(item, |m| m.id.as_ref())
                    }
                    Kind::KotPcbShape => kiid::<board::BoardGraphicShape>(item, |m| m.id.as_ref()),
                    Kind::KotPcbText => kiid::<board::BoardText>(item, |m| m.id.as_ref()),
                    Kind::KotPcbTextbox => kiid::<board::BoardTextBox>(item, |m| m.id.as_ref()),
                    Kind::KotPcbTrace => kiid::<board::Track>(item, |m| m.id.as_ref()),
                    Kind::KotPcbArc => kiid::<board::Arc>(item, |m| m.id.as_ref()),
                    Kind::KotPcbVia => kiid::<board::Via>(item, |m| m.id.as_ref()),
                    Kind::KotPcbZone => kiid::<board::Zone>(item, |m| m.id.as_ref()),
                    Kind::KotPcbDimension => kiid::<board::Dimension>(item, |m| m.id.as_ref()),
                    Kind::KotPcbBarcode => kiid::<board::Barcode>(item, |m| m.id.as_ref()),
                    _ => kiid::<board::ReferenceImage>(item, |m| m.id.as_ref()),
                }?;
                if seen.insert(id.clone()) {
                    ids.push(id);
                } else {
                    shared_kiid_count += 1;
                }
            }
            if !items.is_empty() {
                measured.insert(key.to_string(), items.len());
            }
        }
        for (kind, key) in UNREADABLE {
            let reason = match self.list_class_in(document.clone(), kind, key)? {
                Listed::Refused(reason) => reason,
                Listed::Items(items) if items.is_empty() => continue,
                Listed::Items(items) => UnavailableReason::Undecodable {
                    listed_count: items.len(),
                },
            };
            unavailable.push(IpcUnavailableItemClass {
                class: key.to_string(),
                reason,
            });
        }

        let boxes = self.get_item_boxes_in(document, &ids)?;
        let mut extents: Option<IpcBoardExtents> = None;
        for bounds in boxes.values() {
            let (position, size) = (bounds.position.as_ref(), bounds.size.as_ref());
            let (Some(position), Some(size)) = (position, size) else {
                anyhow::bail!("KiCad returned a bounding box without a position or size");
            };
            let (x0, y0) = (
                crate::builders::nm_to_mm(position.x_nm),
                crate::builders::nm_to_mm(position.y_nm),
            );
            let (x1, y1) = (
                crate::builders::nm_to_mm(position.x_nm + size.x_nm),
                crate::builders::nm_to_mm(position.y_nm + size.y_nm),
            );
            extents = Some(match extents {
                None => IpcBoardExtents {
                    min: IpcVector2 { x: x0, y: y0 },
                    max: IpcVector2 { x: x1, y: y1 },
                },
                Some(e) => IpcBoardExtents {
                    min: IpcVector2 {
                        x: e.min.x.min(x0),
                        y: e.min.y.min(y0),
                    },
                    max: IpcVector2 {
                        x: e.max.x.max(x1),
                        y: e.max.y.max(y1),
                    },
                },
            });
        }
        Ok(IpcBoardBounds {
            extents,
            measured,
            shared_kiid_count,
            unavailable,
        })
    }

    /// List one class for [`Self::get_board_bounds_in`], separating KiCad's
    /// refusal of the class from a failure of the read.
    fn list_class_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        kind: kiapi::common::types::KiCadObjectType,
        key: &str,
    ) -> Result<Listed> {
        match self.get_items_of_types_in(document, &[kind]) {
            Ok(items) => Ok(Listed::Items(items)),
            Err(error) => match ApiStatusError::from_error(&error) {
                Some(status)
                    if status.code == kiapi::common::ApiStatusCode::AsBadRequest as i32 =>
                {
                    Ok(Listed::Refused(UnavailableReason::Refused {
                        status: status.code_name.clone(),
                        message: status.message.clone(),
                    }))
                }
                _ => Err(error.context(format!("KiCad did not list the board's {key}"))),
            },
        }
    }

    /// Get enabled layers.
    pub fn get_layers(&self) -> Result<Vec<IpcLayer>> {
        self.get_layers_in(self.get_board_document()?)
    }

    /// As [`Self::get_layers`], targeting a specific open document.
    pub fn get_layers_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<Vec<IpcLayer>> {
        Ok(self.get_enabled_layers_in(document)?.layers)
    }

    /// As [`Self::get_layers_in`], keeping the copper count KiCad reports
    /// beside the layer list instead of leaving callers to derive it.
    pub fn get_enabled_layers_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<IpcEnabledLayers> {
        let cmd = kiapi::board::commands::GetBoardEnabledLayers {
            board: Some(document),
        };
        let resp_any = self.send_command(&cmd, "kiapi.board.commands.GetBoardEnabledLayers")?;
        // No board has zero enabled layers — Edge.Cuts and the courtyards
        // cannot be disabled. An `AS_OK` with no body is KiCad declining to
        // answer, and returning it as an empty stackup would report that
        // non-answer as the board's live layer set.
        let Some(any) = resp_any else {
            anyhow::bail!("KiCad returned no enabled-layer set for the requested board");
        };
        let resp: kiapi::board::commands::BoardEnabledLayersResponse = unpack_any(&any)?;
        let layers = resp
            .layers
            .iter()
            .map(|&l| {
                let bl = kiapi::board::types::BoardLayer::try_from(l)
                    .unwrap_or(kiapi::board::types::BoardLayer::BlUndefined);
                IpcLayer {
                    name: bl
                        .as_str_name()
                        .trim_start_matches("BL_")
                        .replace('_', ".")
                        .to_string(),
                    id: l,
                    kind: String::new(),
                    display_name: None,
                }
            })
            .collect();
        Ok(IpcEnabledLayers {
            copper_layer_count: resp.copper_layer_count,
            layers,
        })
    }

    /// As [`Self::get_enabled_layers_in`], also resolving the name KiCad shows
    /// for each layer, within [`LAYER_NAME_BUDGET`].
    ///
    /// `GetBoardEnabledLayers` answers with layer ids only, and the name a user
    /// sees may be a rename held in the editor. `GetBoardLayerName` is the only
    /// command that knows it, and it takes one layer per call, so the round
    /// trips are KiCad's shape rather than a choice.
    pub fn get_enabled_layers_with_names_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<IpcEnabledLayers> {
        self.get_enabled_layers_named_within(document, LAYER_NAME_BUDGET)
    }

    /// The same, with an explicit budget for the name lookups — for a caller
    /// on a tighter deadline than [`LAYER_NAME_BUDGET`], and for tests, which
    /// can exhaust it without waiting on a wedged KiCad.
    ///
    /// `budget` bounds the waiting, not merely the starting: the lookups stop
    /// once it is spent, and each one that does start waits at most what is
    /// left of it.
    pub fn get_enabled_layers_named_within(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        budget: std::time::Duration,
    ) -> Result<IpcEnabledLayers> {
        let mut enabled = self.get_enabled_layers_in(document.clone())?;
        let deadline = std::time::Instant::now() + budget;
        for (resolved, layer) in enabled.layers.iter_mut().enumerate() {
            // Every command opens its own socket, and each one of these is a
            // whole round trip, so at the default receive timeout a KiCad that
            // stops answering partway through a full stackup would hold this
            // read for a quarter of an hour. The names are a nicety — the
            // canonical name is always there — so they get a budget.
            //
            // The budget has to be the receive timeout too, not just the
            // gate on starting another lookup: a lookup begun a millisecond
            // before the deadline would otherwise wait out the default
            // 30 s on its own, and overrun the bound by three times over.
            let remaining = deadline.saturating_duration_since(std::time::Instant::now());
            if remaining.is_zero() {
                tracing::warn!(
                    named = resolved,
                    unnamed = enabled.layers.len() - resolved,
                    budget_secs = budget.as_secs_f64(),
                    "KiCad is answering layer-name lookups too slowly; reporting the canonical \
                     name for the rest"
                );
                break;
            }
            match self.get_board_layer_name_within(document.clone(), layer.id, remaining) {
                Ok(name) => layer.display_name = Some(name),
                // A KiCad that declines one layer's name has still answered,
                // and the enabled set it gave is good. Leaving `display_name`
                // unset says so, and beats failing a whole live read over one
                // cosmetic lookup — callers fall back to the canonical name.
                Err(error) if !crate::is_transport_unreachable(&error) => {
                    tracing::warn!(
                        layer = layer.id,
                        error = %error,
                        "KiCad did not name this board layer; reporting its canonical name"
                    );
                }
                // A transport that died mid-loop is different in kind: the
                // editor may be gone, so the partial read must not be dressed
                // up as a complete live answer.
                Err(error) => return Err(error),
            }
        }
        Ok(enabled)
    }

    /// The name KiCad shows for one layer of an open board — the canonical
    /// spelling, or the user's rename of it.
    pub fn get_board_layer_name_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        layer: i32,
    ) -> Result<String> {
        self.get_board_layer_name_within(document, layer, COMMAND_RECV_TIMEOUT)
    }

    /// As [`Self::get_board_layer_name_in`], waiting at most `recv_timeout`
    /// for the reply — the remaining share of a caller's naming budget.
    fn get_board_layer_name_within(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
        layer: i32,
        recv_timeout: std::time::Duration,
    ) -> Result<String> {
        let cmd = kiapi::board::commands::GetBoardLayerName {
            board: Some(document),
            layer,
        };
        let resp: kiapi::board::commands::BoardLayerNameResponse = unpack_required(
            self.send_command_within(&cmd, "kiapi.board.commands.GetBoardLayerName", recv_timeout)?,
            "GetBoardLayerName",
        )?;
        Ok(resp.name)
    }

    /// The requested board's physical stackup, top to bottom, through
    /// `GetBoardStackup`.
    ///
    /// KiCad serves the board's own stackup, or its default one when the board
    /// defines none, and the answer does not say which. KiCad 10 declares
    /// `UpdateBoardStackup` but does not implement it, so this is read-only.
    pub fn get_board_stackup_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<IpcBoardStackup> {
        let any = self.get_board_stackup_response_in(document)?;
        let resp: kiapi::board::commands::BoardStackupResponse = unpack_any(&any)?;
        let stackup = resp
            .stackup
            .context("KiCad's BoardStackupResponse carries no stackup")?;
        Ok(stackup_from_proto(&stackup))
    }

    /// KiCad's `GetBoardStackup` answer for the requested board as KiCad sent
    /// it, checked to be a `BoardStackupResponse` and not decoded, as
    /// [`Self::get_items_in`] returns items. A capture of KiCad's own message
    /// is taken from this.
    pub fn get_board_stackup_response_in(
        &self,
        document: kiapi::common::types::DocumentSpecifier,
    ) -> Result<prost_types::Any> {
        let cmd = kiapi::board::commands::GetBoardStackup {
            board: Some(document),
        };
        let resp_any = self.send_command(&cmd, "kiapi.board.commands.GetBoardStackup")?;
        // Every board has copper, so an `AS_OK` with no body is KiCad declining
        // to answer, not a board without a stackup.
        let Some(any) = resp_any else {
            anyhow::bail!("KiCad returned no stackup for the requested board");
        };
        if !crate::builders::any_is(&any, "kiapi.board.commands.BoardStackupResponse") {
            anyhow::bail!(
                "KiCad answered GetBoardStackup with '{}', not a BoardStackupResponse",
                any.type_url
            );
        }
        Ok(any)
    }

    /// The full path KiCad itself reports for one of its binaries, such as
    /// `pcbnew`. The answer comes from the running installation, so a
    /// relaunch uses the same KiCad the user had open.
    pub fn get_kicad_binary_path(&self, binary_name: &str) -> Result<String> {
        let cmd = kiapi::common::commands::GetKiCadBinaryPath {
            binary_name: binary_name.to_string(),
        };
        let response: kiapi::common::commands::PathResponse = unpack_required(
            self.send_command(&cmd, "kiapi.common.commands.GetKiCadBinaryPath")?,
            "GetKiCadBinaryPath",
        )?;
        Ok(response.path)
    }

    /// Run an arbitrary tool action in KiCAD (e.g. to trigger a refresh).
    pub fn run_action(&self, action: &str) -> Result<()> {
        let cmd = kiapi::common::commands::RunAction {
            action: action.to_string(),
        };
        self.send_command(&cmd, "kiapi.common.commands.RunAction")?;
        Ok(())
    }
}

/// True when `rotation` keeps axis-aligned shapes axis-aligned.
fn is_cardinal_rotation(rotation_deg: f64) -> bool {
    let r = rotation_deg.rem_euclid(90.0);
    r.abs() < 1e-9 || (90.0 - r).abs() < 1e-9
}

/// Normalize a text angle the way KiCAD keeps labels readable: fold into
/// [0, 360), then flip anything that would read upside down by 180°.
fn readable_text_angle(deg: f64) -> f64 {
    let mut angle = deg.rem_euclid(360.0);
    if angle > 90.0 && angle <= 270.0 {
        angle -= 180.0;
    }
    angle
}

/// Transform one footprint-local graphic into an absolute-board-space child
/// item for a `FootprintInstance` (see [`KiCadIpcClient::build_footprint_item`]).
/// The pad-stack shape for a footprint-file pad shape token. An unknown token
/// is refused: it used to become a rectangle, which is copper the library
/// never drew.
fn pad_stack_shape(shape: &str) -> Result<kiapi::board::types::PadStackShape> {
    use kiapi::board::types::PadStackShape;
    Ok(match shape {
        "circle" => PadStackShape::PssCircle,
        "rect" => PadStackShape::PssRectangle,
        "oval" => PadStackShape::PssOval,
        "trapezoid" => PadStackShape::PssTrapezoid,
        "roundrect" => PadStackShape::PssRoundrect,
        "chamfered_rect" => PadStackShape::PssChamferedrect,
        "custom" => PadStackShape::PssCustom,
        other => anyhow::bail!("pad shape '{other}' is not a KiCad pad shape"),
    })
}

fn build_graphic_child(
    graphic: &IpcGraphicDefinition,
    x: f64,
    y: f64,
    rotation: f64,
) -> prost_types::Any {
    use crate::builders;
    const SHAPE: &str = "kiapi.board.types.BoardGraphicShape";
    let xf = |(px, py): (f64, f64)| konnect_sexp::geometry::transform_pad(px, py, x, y, rotation);
    match graphic {
        IpcGraphicDefinition::Line {
            start,
            end,
            layer,
            width,
        } => {
            let (x1, y1) = xf(*start);
            let (x2, y2) = xf(*end);
            builders::pack_any(
                &builders::board_segment(layer, *width, x1, y1, x2, y2),
                SHAPE,
            )
        }
        IpcGraphicDefinition::Rect {
            start,
            end,
            layer,
            width,
            filled,
        } => {
            if is_cardinal_rotation(rotation) {
                // A 90°-multiple keeps the rectangle axis-aligned; rotate the
                // corners and re-normalize which one is top-left.
                let (x1, y1) = xf(*start);
                let (x2, y2) = xf(*end);
                builders::pack_any(
                    &builders::board_rectangle(
                        layer,
                        *width,
                        x1.min(x2),
                        y1.min(y2),
                        x1.max(x2),
                        y1.max(y2),
                        *filled,
                    ),
                    SHAPE,
                )
            } else {
                // The Rectangle message is axis-aligned by construction, so a
                // non-cardinal rotation emits the four rotated corners as a
                // polygon — the same degradation EDA_SHAPE::Rotate applies.
                let corners = vec![
                    xf(*start),
                    xf((end.0, start.1)),
                    xf(*end),
                    xf((start.0, end.1)),
                ];
                builders::pack_any(
                    &builders::board_polygon(layer, *width, *filled, &[corners]),
                    SHAPE,
                )
            }
        }
        IpcGraphicDefinition::Circle {
            center,
            end,
            layer,
            width,
            filled,
        } => {
            let (cx, cy) = xf(*center);
            // The radius is rotation-invariant; keep KiCAD's center +
            // circumference-point encoding by re-deriving it from the length.
            let radius = ((end.0 - center.0).powi(2) + (end.1 - center.1).powi(2)).sqrt();
            builders::pack_any(
                &builders::board_circle(layer, *width, cx, cy, radius, *filled),
                SHAPE,
            )
        }
        IpcGraphicDefinition::Arc {
            start,
            mid,
            end,
            layer,
            width,
        } => {
            let (sx, sy) = xf(*start);
            let (mx, my) = xf(*mid);
            let (ex, ey) = xf(*end);
            builders::pack_any(
                &builders::board_arc(layer, *width, sx, sy, mx, my, ex, ey),
                SHAPE,
            )
        }
        IpcGraphicDefinition::Poly {
            points,
            layer,
            width,
            filled,
        } => {
            let transformed: Vec<(f64, f64)> = points.iter().map(|p| xf(*p)).collect();
            builders::pack_any(
                &builders::board_polygon(layer, *width, *filled, &[transformed]),
                SHAPE,
            )
        }
        IpcGraphicDefinition::Text {
            text,
            position,
            rotation: text_rotation,
            layer,
            size,
            stroke_width_mm,
        } => {
            let (tx, ty) = xf(*position);
            builders::pack_any(
                &builders::board_text_with_stroke_width(
                    layer,
                    text,
                    tx,
                    ty,
                    *size,
                    *stroke_width_mm,
                    readable_text_angle(text_rotation + rotation),
                    false,
                ),
                "kiapi.board.types.BoardText",
            )
        }
    }
}

/// The reference designator text of a placed footprint, or `""` when the
/// instance carries no reference field.
fn footprint_reference(footprint: &kiapi::board::types::FootprintInstance) -> &str {
    footprint
        .reference_field
        .as_ref()
        .and_then(|field| field.text.as_ref())
        .and_then(|text| text.text.as_ref())
        .map(|text| text.text.as_str())
        .unwrap_or("")
}

fn header_for(
    document: kiapi::common::types::DocumentSpecifier,
) -> kiapi::common::types::ItemHeader {
    kiapi::common::types::ItemHeader {
        document: Some(document),
        container: None,
        field_mask: None,
    }
}

fn board_document_path(document: &kiapi::common::types::DocumentSpecifier) -> Option<PathBuf> {
    use kiapi::common::types::document_specifier::Identifier;

    let Identifier::BoardFilename(filename) = document.identifier.as_ref()? else {
        return None;
    };
    let path = PathBuf::from(filename);
    if path.is_absolute() {
        return Some(path);
    }
    document
        .project
        .as_ref()
        .filter(|project| !project.path.is_empty())
        .map(|project| PathBuf::from(&project.path).join(&path))
        .or(Some(path))
}

fn editor_document_from_specifier(
    expected: IpcEditorKind,
    document: kiapi::common::types::DocumentSpecifier,
) -> Result<IpcEditorDocument> {
    use kiapi::common::types::document_specifier::Identifier;

    let expected_type = match expected {
        IpcEditorKind::Schematic => kiapi::common::types::DocumentType::DoctypeSchematic,
        IpcEditorKind::Pcb => kiapi::common::types::DocumentType::DoctypePcb,
    };
    if document.r#type != expected_type as i32 {
        return Err(anyhow::Error::new(IpcDocumentObservationError {
            editor: expected,
            reason: format!(
                "requested {}, observed {}",
                expected_type.as_str_name(),
                kiapi::common::types::DocumentType::try_from(document.r#type)
                    .map(|kind| kind.as_str_name().to_string())
                    .unwrap_or_else(|_| document.r#type.to_string())
            ),
        }));
    }

    let project = document.project.as_ref().map(|project| IpcProjectIdentity {
        name: project.name.clone(),
        path: project.path.clone(),
    });
    let (document_path, sheet_instance_path) = match (expected, document.identifier.as_ref()) {
        (IpcEditorKind::Pcb, Some(Identifier::BoardFilename(filename))) if !filename.is_empty() => {
            (
                board_document_path(&document).map(|path| path.display().to_string()),
                None,
            )
        }
        (IpcEditorKind::Schematic, Some(Identifier::SheetPath(path)))
            if !path.path.is_empty() && path.path.iter().all(|id| !id.value.is_empty()) =>
        {
            (
                None,
                Some(IpcSheetInstancePath {
                    kiids: path.path.iter().map(|id| id.value.clone()).collect(),
                    human_readable: path.path_human_readable.clone(),
                }),
            )
        }
        _ => {
            return Err(anyhow::Error::new(IpcDocumentObservationError {
                editor: expected,
                reason: "missing or empty document identifier".to_string(),
            }));
        }
    };

    Ok(IpcEditorDocument {
        editor: expected,
        project,
        document_path,
        sheet_instance_path,
    })
}

fn selection_document_identity_matches(
    requested: &IpcEditorDocument,
    observed: &IpcEditorDocument,
) -> bool {
    if requested.editor != observed.editor || requested.project != observed.project {
        return false;
    }
    match requested.editor {
        IpcEditorKind::Pcb => {
            requested.document_path.is_some()
                && requested.document_path == observed.document_path
                && requested.sheet_instance_path.is_none()
        }
        IpcEditorKind::Schematic => {
            requested.document_path.is_none()
                && requested
                    .sheet_instance_path
                    .as_ref()
                    .is_some_and(|requested_path| {
                        observed
                            .sheet_instance_path
                            .as_ref()
                            .is_some_and(|observed_path| {
                                requested_path.kiids == observed_path.kiids
                            })
                    })
        }
    }
}

fn selection_target_error(
    kind: IpcSelectionObservationErrorKind,
    requested: &IpcEditorDocument,
    candidates: Vec<String>,
    reason: &str,
) -> anyhow::Error {
    anyhow::Error::new(IpcSelectionObservationError {
        kind,
        editor: requested.editor,
        requested: editor_document_label(requested),
        candidates,
        reason: reason.to_string(),
    })
}

fn editor_document_label(document: &IpcEditorDocument) -> String {
    let project = document
        .project
        .as_ref()
        .map(|project| format!("{} at {}", project.name, project.path))
        .unwrap_or_else(|| "standalone project".to_string());
    match document.editor {
        IpcEditorKind::Pcb => format!(
            "PCB {} in {project}",
            document
                .document_path
                .as_deref()
                .unwrap_or("<missing path>")
        ),
        IpcEditorKind::Schematic => format!(
            "schematic sheet {} in {project}",
            document
                .sheet_instance_path
                .as_ref()
                .map(|path| {
                    if path.human_readable.is_empty() {
                        path.kiids.join("/")
                    } else {
                        path.human_readable.clone()
                    }
                })
                .unwrap_or_else(|| "<missing instance path>".to_string())
        ),
    }
}

fn document_specifier_label(document: &kiapi::common::types::DocumentSpecifier) -> String {
    let editor = match kiapi::common::types::DocumentType::try_from(document.r#type) {
        Ok(kiapi::common::types::DocumentType::DoctypeSchematic) => IpcEditorKind::Schematic,
        _ => IpcEditorKind::Pcb,
    };
    editor_document_from_specifier(editor, document.clone())
        .map(|document| editor_document_label(&document))
        .unwrap_or_else(|_| "malformed live document".to_string())
}

fn decode_selected_object(
    editor: IpcEditorKind,
    item: &prost_types::Any,
) -> Result<IpcSelectedObject> {
    let protocol_type = crate::builders::any_type_name(item);
    macro_rules! selected {
        ($message:ty, $kind:literal, $id:expr) => {{
            let decoded: $message = unpack_any(item).map_err(|error| {
                malformed_selected_object(editor, protocol_type, format!("decode failed: {error}"))
            })?;
            selected_object_from_id(editor, protocol_type, $kind, $id(&decoded))
        }};
    }

    match protocol_type {
        "kiapi.board.types.FootprintInstance" => selected!(
            kiapi::board::types::FootprintInstance,
            "pcb_footprint",
            |value: &kiapi::board::types::FootprintInstance| value.id.clone()
        ),
        "kiapi.board.types.Pad" => selected!(
            kiapi::board::types::Pad,
            "pcb_pad",
            |value: &kiapi::board::types::Pad| value.id.clone()
        ),
        "kiapi.board.types.BoardGraphicShape" => selected!(
            kiapi::board::types::BoardGraphicShape,
            "pcb_shape",
            |value: &kiapi::board::types::BoardGraphicShape| value.id.clone()
        ),
        "kiapi.board.types.BoardText" => selected!(
            kiapi::board::types::BoardText,
            "pcb_text",
            |value: &kiapi::board::types::BoardText| value.id.clone()
        ),
        "kiapi.board.types.BoardTextBox" => selected!(
            kiapi::board::types::BoardTextBox,
            "pcb_text_box",
            |value: &kiapi::board::types::BoardTextBox| value.id.clone()
        ),
        "kiapi.board.types.Track" => selected!(
            kiapi::board::types::Track,
            "pcb_trace",
            |value: &kiapi::board::types::Track| value.id.clone()
        ),
        "kiapi.board.types.Via" => selected!(
            kiapi::board::types::Via,
            "pcb_via",
            |value: &kiapi::board::types::Via| value.id.clone()
        ),
        "kiapi.board.types.Arc" => selected!(
            kiapi::board::types::Arc,
            "pcb_arc",
            |value: &kiapi::board::types::Arc| value.id.clone()
        ),
        "kiapi.board.types.Dimension" => selected!(
            kiapi::board::types::Dimension,
            "pcb_dimension",
            |value: &kiapi::board::types::Dimension| value.id.clone()
        ),
        "kiapi.board.types.Zone" => selected!(
            kiapi::board::types::Zone,
            "pcb_zone",
            |value: &kiapi::board::types::Zone| value.id.clone()
        ),
        "kiapi.board.types.Group" => selected!(
            kiapi::board::types::Group,
            "pcb_group",
            |value: &kiapi::board::types::Group| value.id.clone()
        ),
        "kiapi.board.types.Field" => selected!(
            kiapi::board::types::Field,
            "pcb_field",
            |value: &kiapi::board::types::Field| value
                .text
                .as_ref()
                .and_then(|text| text.id.clone())
        ),
        "kiapi.schematic.types.Line" => selected!(
            kiapi::schematic::types::Line,
            "schematic_line",
            |value: &kiapi::schematic::types::Line| value.id.clone()
        ),
        "kiapi.schematic.types.LocalLabel" => selected!(
            kiapi::schematic::types::LocalLabel,
            "schematic_label",
            |value: &kiapi::schematic::types::LocalLabel| value.id.clone()
        ),
        "kiapi.schematic.types.GlobalLabel" => selected!(
            kiapi::schematic::types::GlobalLabel,
            "schematic_global_label",
            |value: &kiapi::schematic::types::GlobalLabel| value.id.clone()
        ),
        "kiapi.schematic.types.HierarchicalLabel" => selected!(
            kiapi::schematic::types::HierarchicalLabel,
            "schematic_hierarchical_label",
            |value: &kiapi::schematic::types::HierarchicalLabel| value.id.clone()
        ),
        "kiapi.schematic.types.DirectiveLabel" => selected!(
            kiapi::schematic::types::DirectiveLabel,
            "schematic_directive_label",
            |value: &kiapi::schematic::types::DirectiveLabel| value.id.clone()
        ),
        _ => Err(anyhow::Error::new(IpcSelectionObservationError {
            kind: IpcSelectionObservationErrorKind::UnsupportedObjectType,
            editor,
            requested: protocol_type.to_string(),
            candidates: Vec::new(),
            reason: "the bundled stable KiCad protocol cannot decode this selected object type"
                .to_string(),
        })),
    }
}

fn selected_object_from_id(
    editor: IpcEditorKind,
    protocol_type: &str,
    object_type: &str,
    id: Option<kiapi::common::types::Kiid>,
) -> Result<IpcSelectedObject> {
    let Some(id) = id.filter(|id| !id.value.is_empty()) else {
        return Err(malformed_selected_object(
            editor,
            protocol_type,
            "selected object has no stable KIID".to_string(),
        ));
    };
    Ok(IpcSelectedObject {
        kiid: id.value,
        object_type: object_type.to_string(),
        protocol_type: protocol_type.to_string(),
    })
}

fn malformed_selected_object(
    editor: IpcEditorKind,
    protocol_type: &str,
    reason: String,
) -> anyhow::Error {
    anyhow::Error::new(IpcSelectionObservationError {
        kind: IpcSelectionObservationErrorKind::MalformedSelectedObject,
        editor,
        requested: protocol_type.to_string(),
        candidates: Vec::new(),
        reason,
    })
}

fn selection_kiids(observation: &IpcSelectionObservation) -> Vec<String> {
    let mut kiids = observation
        .selected_objects
        .iter()
        .map(|object| object.kiid.clone())
        .collect::<Vec<_>>();
    kiids.sort();
    kiids
}

fn selection_mutation_error(
    operation: IpcSelectionMutation,
    requested_kiids: &[String],
    before_kiids: Vec<String>,
    after_kiids: Vec<String>,
    kind: IpcSelectionMutationErrorKind,
    reason: &str,
) -> anyhow::Error {
    anyhow::Error::new(IpcSelectionMutationError {
        kind,
        operation,
        requested_kiids: requested_kiids.to_vec(),
        before_kiids,
        after_kiids,
        reason: reason.to_string(),
    })
}

fn editor_capabilities(
    editor: IpcEditorKind,
    version: &IpcKiCadVersion,
    addressable: bool,
) -> IpcEditorCapabilities {
    let available = |source: &str| IpcCapability {
        availability: IpcCapabilityAvailability::Available,
        evidence_source: source.to_string(),
        reason: None,
    };
    let unsupported = |source: &str, reason: &str| IpcCapability {
        availability: IpcCapabilityAvailability::Unsupported,
        evidence_source: source.to_string(),
        reason: Some(reason.to_string()),
    };

    let documents = if addressable {
        available("kicad_ipc_runtime_probe")
    } else {
        unsupported(
            "kicad_ipc_runtime_probe",
            "the configured endpoint did not handle this editor's document query",
        )
    };
    let selection = if addressable && version.major >= 10 {
        available("kicad_version_and_typed_protocol")
    } else {
        unsupported(
            "kicad_version_and_typed_protocol",
            "selection requires an addressable KiCad 10-or-newer editor endpoint",
        )
    };
    let no_active_context = unsupported(
        "konnect_bundled_kicad_protocol",
        "no stable typed active-frame, active-document, or active-sheet query is available",
    );
    let no_activation = unsupported(
        "konnect_bundled_kicad_protocol",
        match editor {
            IpcEditorKind::Schematic => {
                "no stable typed exact schematic/sheet activation command is available"
            }
            IpcEditorKind::Pcb => "no stable typed exact PCB activation command is available",
        },
    );
    let no_reveal = unsupported(
        "konnect_bundled_kicad_protocol",
        "selection is typed, but reveal/center/fit has no stable typed command",
    );
    let cross_probe = if addressable && version.major >= 10 {
        available("konnect_saved_structure_and_typed_live_context")
    } else {
        unsupported(
            "konnect_saved_structure_and_typed_live_context",
            "cross-probe resolution requires an addressable KiCad 10-or-newer editor endpoint",
        )
    };

    IpcEditorCapabilities {
        observe_documents: documents,
        observe_active_context: no_active_context,
        read_selection: selection.clone(),
        mutate_selection: selection,
        activate_document: no_activation.clone(),
        activate_sheet: no_activation,
        reveal_object: no_reveal.clone(),
        center_object: no_reveal.clone(),
        fit_view: no_reveal,
        cross_probe,
    }
}

fn replace_pad_thermal_angle(
    footprint: &mut kiapi::board::types::FootprintInstance,
    number: &str,
    angle: f64,
) -> Result<f64> {
    if !angle.is_finite() || !(0.0..360.0).contains(&angle) {
        anyhow::bail!("thermal angle must be finite and in [0, 360)");
    }
    let definition = footprint
        .definition
        .as_mut()
        .context("footprint has no definition")?;
    let mut matches = Vec::new();
    for (index, item) in definition.items.iter().enumerate() {
        if !crate::builders::any_is(item, "kiapi.board.types.Pad") {
            continue;
        }
        let pad = kiapi::board::types::Pad::decode(item.value.as_slice())?;
        if pad.number == number {
            matches.push((index, pad));
        }
    }
    if matches.len() != 1 {
        anyhow::bail!(
            "expected exactly one pad numbered {number}, found {}",
            matches.len()
        );
    }
    let (index, mut pad) = matches.pop().unwrap();
    let stack = pad.pad_stack.as_mut().context("pad has no padstack")?;
    if stack
        .copper_layers
        .iter()
        .any(|layer| layer.zone_settings.is_some())
    {
        anyhow::bail!("per-layer zone overrides are not supported by this tool");
    }
    let spokes = stack
        .zone_settings
        .as_mut()
        .and_then(|settings| settings.thermal_spokes.as_mut())
        .context("pad has no explicit thermal settings; refusing to invent inherited settings")?;
    let stored_angle = spokes
        .angle
        .as_mut()
        .context("pad has no explicit thermal angle")?;
    let before = stored_angle.value_degrees;
    stored_angle.value_degrees = angle;
    definition.items[index] = pack_any(&pad, "kiapi.board.types.Pad");
    Ok(before)
}

#[cfg(test)]
mod pad_thermal_angle_tests {
    use super::*;
    fn example() -> kiapi::board::types::FootprintInstance {
        use kiapi::board::types::*;
        let pad = Pad {
            number: "3".into(),
            position: Some(kiapi::common::types::Vector2 {
                x_nm: 123,
                y_nm: 456,
            }),
            pad_stack: Some(PadStack {
                zone_settings: Some(ZoneConnectionSettings {
                    zone_connection: 3,
                    thermal_spokes: Some(ThermalSpokeSettings {
                        angle: Some(kiapi::common::types::Angle {
                            value_degrees: 90.0,
                        }),
                        width: Some(kiapi::common::types::Distance { value_nm: 254000 }),
                        gap: Some(kiapi::common::types::Distance { value_nm: 200000 }),
                    }),
                }),
                ..Default::default()
            }),
            ..Default::default()
        };
        FootprintInstance {
            definition: Some(Footprint {
                items: vec![
                    pack_any(&pad, "kiapi.board.types.Pad"),
                    pack_any(
                        &BoardGraphicShape::default(),
                        "kiapi.board.types.BoardGraphicShape",
                    ),
                ],
                ..Default::default()
            }),
            ..Default::default()
        }
    }
    #[test]
    fn changes_only_angle_and_roundtrips() {
        let mut fp = example();
        let original = fp.clone();
        assert_eq!(replace_pad_thermal_angle(&mut fp, "3", 45.0).unwrap(), 90.0);
        assert_ne!(fp, original);
        assert_eq!(replace_pad_thermal_angle(&mut fp, "3", 90.0).unwrap(), 45.0);
        assert_eq!(fp, original);
    }
    #[test]
    fn rejects_missing_duplicate_and_invalid_without_mutation() {
        let mut fp = example();
        let original = fp.clone();
        assert!(replace_pad_thermal_angle(&mut fp, "2", 45.0).is_err());
        assert!(replace_pad_thermal_angle(&mut fp, "3", f64::NAN).is_err());
        assert!(replace_pad_thermal_angle(&mut fp, "3", 360.0).is_err());
        assert_eq!(fp, original);
        let items = &mut fp.definition.as_mut().unwrap().items;
        items.push(items[0].clone());
        let original = fp.clone();
        assert!(replace_pad_thermal_angle(&mut fp, "3", 45.0).is_err());
        assert_eq!(fp, original);
    }
    #[test]
    fn rejects_inherited_or_per_layer_settings() {
        for per_layer in [false, true] {
            let mut fp = example();
            let item = &mut fp.definition.as_mut().unwrap().items[0];
            let mut pad = kiapi::board::types::Pad::decode(item.value.as_slice()).unwrap();
            let stack = pad.pad_stack.as_mut().unwrap();
            if per_layer {
                stack
                    .copper_layers
                    .push(kiapi::board::types::PadStackLayer {
                        zone_settings: Some(Default::default()),
                        ..Default::default()
                    });
            } else {
                stack.zone_settings = None;
            }
            *item = pack_any(&pad, "kiapi.board.types.Pad");
            let original = fp.clone();
            assert!(replace_pad_thermal_angle(&mut fp, "3", 45.0).is_err());
            assert_eq!(fp, original);
        }
    }
}

fn board_document_label(document: &kiapi::common::types::DocumentSpecifier) -> String {
    board_document_identity(document)
        .map(|path| path.display().to_string())
        .unwrap_or_else(|reason| format!("<unidentified PCB document: {reason}>"))
}

fn board_document_labels(documents: &[kiapi::common::types::DocumentSpecifier]) -> Vec<String> {
    documents.iter().map(board_document_label).collect()
}

/// Resolve exactly one requested board while retaining #407's safety rule:
/// absence is only proven when every reported document identity is readable.
fn select_requested_board(
    documents: &[kiapi::common::types::DocumentSpecifier],
    requested: &Path,
) -> std::result::Result<kiapi::common::types::DocumentSpecifier, BoardTargetError> {
    let requested_label = requested.display().to_string();
    if documents.is_empty() {
        return Err(BoardTargetError::NoOpenDocuments {
            requested: requested_label,
        });
    }

    let requested_identity = comparable_identity(requested).map_err(|reason| {
        BoardTargetError::UnresolvedDocumentIdentities {
            requested: requested_label.clone(),
            reasons: vec![format!(
                "requested path {reason}, so it cannot be compared with KiCad's documents"
            )],
        }
    })?;
    let identities = documents
        .iter()
        .map(board_document_identity)
        .collect::<Vec<_>>();
    let matched = identities
        .iter()
        .enumerate()
        .filter(|(_, identity)| {
            identity
                .as_ref()
                .is_ok_and(|path| *path == requested_identity)
        })
        .map(|(index, _)| index)
        .collect::<Vec<_>>();

    match matched.as_slice() {
        [index] => return Ok(documents[*index].clone()),
        [] => {}
        _ => {
            return Err(BoardTargetError::AmbiguousDocument {
                requested: requested_label,
                candidates: matched
                    .iter()
                    .map(|index| board_document_label(&documents[*index]))
                    .collect(),
            })
        }
    }

    let unresolved = identities
        .iter()
        .filter_map(|identity| identity.as_ref().err().cloned())
        .collect::<Vec<_>>();
    if !unresolved.is_empty() {
        return Err(BoardTargetError::UnresolvedDocumentIdentities {
            requested: requested_label,
            reasons: unresolved,
        });
    }

    let open = identities
        .iter()
        .filter_map(|identity| identity.as_ref().ok())
        .collect::<Vec<_>>();
    if let Some(duplicated) = first_duplicate(&open) {
        return Err(BoardTargetError::UnresolvedDocumentIdentities {
            requested: requested_label,
            reasons: vec![format!(
                "KiCad reports '{}' open more than once",
                duplicated.display()
            )],
        });
    }

    Err(BoardTargetError::WrongDocument {
        requested: requested_label,
        open_documents: open.iter().map(|path| path.display().to_string()).collect(),
    })
}

/// One open PCB document as a path that can be compared with a requested
/// board, or the reason it cannot be.
///
/// The reason is returned rather than logged because it is the whole point: an
/// identity that cannot be compared has to reach the decision, or absence gets
/// concluded from a list that was never read (#426).
///
/// KiCad's own contract is a bare filename plus the project directory —
/// `board_filename` is documented as "a PCB with a given filename, e.g.
/// `board.kicad_pcb`", with `ProjectSpecifier.path` supplying the directory —
/// so a bare name *with* a project path is the ordinary case, and a bare name
/// *without* one is a record Konnect cannot place on disk.
fn board_document_identity(
    document: &kiapi::common::types::DocumentSpecifier,
) -> std::result::Result<PathBuf, String> {
    use kiapi::common::types::document_specifier::Identifier;

    let filename = match document.identifier.as_ref() {
        Some(Identifier::BoardFilename(filename)) => filename,
        Some(Identifier::LibId(_)) => {
            return Err("a PCB document identified by a library id".to_string())
        }
        Some(Identifier::SheetPath(_)) => {
            return Err("a PCB document identified by a sheet path".to_string())
        }
        None => return Err("a PCB document that reports no identifier".to_string()),
    };
    if filename.trim().is_empty() {
        return Err("a PCB document with an empty board filename".to_string());
    }

    let path = PathBuf::from(filename);
    let absolute = if path.is_absolute() {
        path
    } else {
        match document.project.as_ref().map(|project| &project.path) {
            Some(project_path) if Path::new(project_path).is_absolute() => {
                Path::new(project_path).join(&path)
            }
            _ => {
                return Err(format!(
                    "the bare filename '{filename}' with no project directory"
                ))
            }
        }
    };
    comparable_identity(&absolute).map_err(|reason| format!("'{filename}' {reason}"))
}

/// An absolute path reduced to the form two paths can be compared in, or the
/// reason the filesystem could not say.
///
/// A path that does not exist is still comparable — it is normalized
/// lexically, so a board deleted out from under an open editor still compares
/// equal to itself. Any *other* failure (a permission denied on a parent
/// directory, a symlink loop) means the two paths might name one file and
/// might not, which is exactly the case that must fail closed rather than
/// resolve to "different".
fn comparable_identity(path: &Path) -> std::result::Result<PathBuf, String> {
    match path.canonicalize() {
        Ok(resolved) => Ok(resolved),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
            Ok(lexically_normalized(path))
        }
        Err(error) => Err(format!("cannot be resolved on this filesystem: {error}")),
    }
}

/// `.` and `..` removed without touching the filesystem. Only used for paths
/// that do not exist, where `canonicalize` cannot do it.
fn lexically_normalized(path: &Path) -> PathBuf {
    use std::path::Component;

    let mut out = PathBuf::new();
    for component in path.components() {
        match component {
            Component::CurDir => {}
            Component::ParentDir => {
                if !out.pop() {
                    out.push(Component::ParentDir);
                }
            }
            other => out.push(other),
        }
    }
    out
}

/// The first identity that appears twice, if any. KiCad opening one board
/// twice is not a list Konnect models, so it is not one absence can be read
/// from either.
fn first_duplicate<'a>(paths: &[&'a PathBuf]) -> Option<&'a PathBuf> {
    let mut seen = std::collections::HashSet::new();
    paths.iter().copied().find(|path| !seen.insert(*path))
}

/// How many zones the footprints among `items` own.
fn footprint_zone_count(items: &[prost_types::Any]) -> Result<usize> {
    let mut zones = 0;
    for item in items {
        if !crate::builders::any_is(item, "kiapi.board.types.FootprintInstance") {
            continue;
        }
        let footprint = kiapi::board::types::FootprintInstance::decode(item.value.as_slice())
            .context("a footprint item is unreadable")?;
        zones += footprint
            .definition
            .iter()
            .flat_map(|definition| &definition.items)
            .filter(|child| crate::builders::any_is(child, "kiapi.board.types.Zone"))
            .count();
    }
    Ok(zones)
}

/// Keep only the layers in `enabled` on every zone `item` owns, when `item`
/// is a footprint. A zone left with no layer is an error: KiCad has nothing to
/// hold it on.
pub fn fit_footprint_zone_layers(
    item: &mut prost_types::Any,
    enabled: &std::collections::BTreeSet<i32>,
) -> Result<()> {
    if !crate::builders::any_is(item, "kiapi.board.types.FootprintInstance") {
        return Ok(());
    }
    let mut footprint = kiapi::board::types::FootprintInstance::decode(item.value.as_slice())
        .context("a footprint item is unreadable")?;
    let Some(definition) = footprint.definition.as_mut() else {
        return Ok(());
    };
    let mut changed = false;
    for child in &mut definition.items {
        if !crate::builders::any_is(child, "kiapi.board.types.Zone") {
            continue;
        }
        let mut zone = kiapi::board::types::Zone::decode(child.value.as_slice())
            .context("a footprint zone is unreadable")?;
        let before = zone.layers.len();
        zone.layers.retain(|layer| enabled.contains(layer));
        anyhow::ensure!(
            !zone.layers.is_empty(),
            "a zone of the footprint{} is on no layer this board has enabled",
            if zone.name.is_empty() {
                String::new()
            } else {
                format!(" ('{}')", zone.name)
            }
        );
        if zone.layers.len() != before {
            *child = crate::builders::pack_any(&zone, "kiapi.board.types.Zone");
            changed = true;
        }
    }
    if changed {
        *item = crate::builders::pack_any(&footprint, "kiapi.board.types.FootprintInstance");
    }
    Ok(())
}

#[cfg(test)]
mod footprint_zone_tests {
    use super::*;
    use kiapi::board::types::BoardLayer;

    fn footprint_with_zone(layers: &[BoardLayer], name: &str) -> prost_types::Any {
        let zone = kiapi::board::types::Zone {
            layers: layers.iter().map(|layer| *layer as i32).collect(),
            name: name.to_string(),
            ..Default::default()
        };
        let footprint = kiapi::board::types::FootprintInstance {
            definition: Some(kiapi::board::types::Footprint {
                items: vec![crate::builders::pack_any(&zone, "kiapi.board.types.Zone")],
                ..Default::default()
            }),
            ..Default::default()
        };
        crate::builders::pack_any(&footprint, "kiapi.board.types.FootprintInstance")
    }

    fn zone_layers(item: &prost_types::Any) -> Vec<i32> {
        let footprint =
            kiapi::board::types::FootprintInstance::decode(item.value.as_slice()).unwrap();
        kiapi::board::types::Zone::decode(footprint.definition.unwrap().items[0].value.as_slice())
            .unwrap()
            .layers
    }

    #[test]
    fn a_footprint_zone_keeps_only_the_layers_the_board_has() {
        let enabled = [BoardLayer::BlFCu, BoardLayer::BlBCu]
            .map(|layer| layer as i32)
            .into_iter()
            .collect();
        let mut item = footprint_with_zone(
            &[BoardLayer::BlFCu, BoardLayer::BlIn1Cu, BoardLayer::BlBCu],
            "",
        );
        assert_eq!(
            footprint_zone_count(std::slice::from_ref(&item)).unwrap(),
            1
        );
        fit_footprint_zone_layers(&mut item, &enabled).unwrap();
        assert_eq!(
            zone_layers(&item),
            [BoardLayer::BlFCu as i32, BoardLayer::BlBCu as i32]
        );
    }

    #[test]
    fn a_footprint_zone_on_no_enabled_layer_is_refused_by_name() {
        let enabled = [BoardLayer::BlFCu as i32].into_iter().collect();
        let mut item = footprint_with_zone(&[BoardLayer::BlIn3Cu], "Inner keepout");
        let error = fit_footprint_zone_layers(&mut item, &enabled).unwrap_err();
        assert!(
            format!("{error:#}").contains("('Inner keepout') is on no layer"),
            "{error:#}"
        );
    }
}

#[cfg(test)]
mod recovery_tests {
    use super::*;
    use nng::options::Options;
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, Instant};

    #[derive(Clone, Copy, Debug)]
    enum Scenario {
        Success,
        Late,
        Exhausted,
        DropFailed,
        Changed,
        TargetChanged,
        Malformed,
        PublishLate,
        CleanupSlow,
        WrongSnapshot,
        ObserveFailed,
        BeginLate,
    }

    /// The two limits a recovery batch runs under: how long a reply may take
    /// before it counts as late, and the budget every later command shares.
    #[derive(Clone, Copy, Debug)]
    struct Limits {
        receive_timeout: Duration,
        budget: Duration,
    }

    impl Limits {
        /// The longest any command of the batch may wait, and the whole of the
        /// time left to the batch once a reply has come in late.
        fn window(self) -> Duration {
            self.receive_timeout + self.budget
        }
    }

    /// How far past the receive timeout the mock holds a reply it means to be
    /// late. Any amount would do; this only keeps the scenarios short.
    const LATE_BY: Duration = Duration::from_millis(80);

    /// The receive timeout for a scenario in which replies the mock does not
    /// delay must count as on time. Whether a reply is late is a wall-clock
    /// judgement by nature, so this is the one allowance for a slow machine
    /// left in these tests; no assertion measures elapsed time.
    const ROOMY_RECEIVE_TIMEOUT: Duration = Duration::from_secs(1);

    fn limits(scenario: Scenario) -> Limits {
        let (receive_timeout, budget) = match scenario {
            // Nothing is delayed, so nothing may be judged late.
            Scenario::Success => (Duration::from_secs(30), Duration::from_millis(400)),
            // BeginCommit must be on time, and the rollback that follows the
            // late reply must fit in the budget.
            Scenario::Late => (ROOMY_RECEIVE_TIMEOUT, Duration::from_secs(10)),
            // Everything before the publish must be on time.
            Scenario::PublishLate => (ROOMY_RECEIVE_TIMEOUT, Duration::from_millis(400)),
            // The rest end without a confirmed rollback whichever reply is
            // late, so a reply slowed by the machine changes nothing asserted.
            _ => (Duration::from_millis(60), Duration::from_millis(400)),
        };
        Limits {
            receive_timeout,
            budget,
        }
    }

    /// The command whose reply the mock holds back past the receive timeout
    /// and lets the batch go on from, if the scenario has one.
    fn late_command(scenario: Scenario) -> Option<&'static str> {
        match scenario {
            Scenario::Late
            | Scenario::DropFailed
            | Scenario::Changed
            | Scenario::TargetChanged
            | Scenario::Malformed
            | Scenario::CleanupSlow
            | Scenario::WrongSnapshot
            | Scenario::ObserveFailed => Some("Ping"),
            _ => None,
        }
    }

    /// The budget, read off the waits the client actually set rather than off
    /// how long the run took: elapsed time also counts the unbudgeted setup
    /// and every moment the machine spent elsewhere.
    ///
    /// Until a reply is late, each command may wait one receive timeout plus
    /// the budget and no longer. The first late reply fixes a deadline that
    /// far from when its own wait began, and from then on no command starts
    /// at or after it, none is given a wait that could outlast it, and it is
    /// never moved.
    fn assert_waits_honour_the_budget(scenario: Scenario, limits: Limits, waits: &[ReceiveWait]) {
        let waits: Vec<_> = waits.iter().filter(|wait| wait.budgeted).collect();
        let mut shared = None;
        for (index, wait) in waits.iter().enumerate() {
            let Some(deadline) = wait.deadline else {
                assert!(
                    shared.is_none(),
                    "{scenario:?}: {} was sent without the shared deadline: {waits:#?}",
                    wait.command
                );
                assert_eq!(
                    wait.bound,
                    limits.window(),
                    "{scenario:?}: {} may wait for the receive timeout and the budget, no longer",
                    wait.command
                );
                continue;
            };
            let opened_by = *shared.get_or_insert_with(|| {
                let late = index
                    .checked_sub(1)
                    .map(|previous| waits[previous])
                    .unwrap_or_else(|| panic!("{scenario:?}: a deadline with no late reply"));
                late.started + limits.window()
            });
            assert_eq!(
                deadline, opened_by,
                "{scenario:?}: the deadline is the late reply's wait plus the budget, and is \
                 shared rather than renewed: {waits:#?}"
            );
            assert!(
                wait.started < deadline,
                "{scenario:?}: {} was sent after the budget was spent",
                wait.command
            );
            assert!(
                wait.started + wait.bound <= deadline,
                "{scenario:?}: {} was given {:?}, which outlasts the shared deadline by {:?}",
                wait.command,
                wait.bound,
                (wait.started + wait.bound).duration_since(deadline)
            );
        }
        if let Some(late) = late_command(scenario) {
            if let Some(at) = waits.iter().position(|wait| wait.command == late) {
                for wait in &waits[at + 1..] {
                    assert!(
                        wait.deadline.is_some(),
                        "{scenario:?}: {} followed the late {late} reply with no deadline",
                        wait.command
                    );
                }
            }
        }
    }

    fn exercise(scenario: Scenario) -> (Result<()>, Vec<String>, Vec<ReceiveWait>) {
        let limits = limits(scenario);
        let waits = Arc::new(Mutex::new(Vec::<ReceiveWait>::new()));
        let finished = Arc::new(std::sync::atomic::AtomicBool::new(false));
        static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let address = format!(
            "inproc://bounded-recovery-{}",
            NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
        );
        let server = nng::Socket::new(nng::Protocol::Rep0).unwrap();
        server.listen(&address).unwrap();
        let control = server.clone();
        let calls = Arc::new(Mutex::new(Vec::new()));
        let observed = calls.clone();
        let project_directory = tempfile::tempdir().unwrap();
        let document = kiapi::common::types::DocumentSpecifier {
            r#type: kiapi::common::types::DocumentType::DoctypePcb as i32,
            project: Some(kiapi::common::types::ProjectSpecifier {
                name: "test".into(),
                path: project_directory.path().to_string_lossy().into_owned(),
            }),
            identifier: Some(
                kiapi::common::types::document_specifier::Identifier::BoardFilename(
                    "test.kicad_pcb".into(),
                ),
            ),
        };
        let target = document.clone();
        let client_waits = waits.clone();
        let client_finished = finished.clone();
        let worker = std::thread::spawn(move || {
            let mut mutated = false;
            let mut dropped = false;
            let mut received = 0;
            // The mock times its delays from the client's own record of when
            // each wait began, never from its own clock: a reply held until
            // `started + receive_timeout` is late by the client's measure
            // however the two threads were scheduled.
            let wait_of = |index: usize| loop {
                if let Some(wait) = client_waits.lock().unwrap().get(index) {
                    return Some(wait.clone());
                }
                if client_finished.load(std::sync::atomic::Ordering::SeqCst) {
                    return None;
                }
                std::thread::sleep(Duration::from_millis(1));
            };
            let hold_until = |instant: Option<Instant>| {
                if let Some(instant) = instant {
                    std::thread::sleep(instant.saturating_duration_since(Instant::now()));
                }
            };
            let hold_until_late = |index: usize| {
                hold_until(
                    wait_of(index).map(|wait| wait.started + limits.receive_timeout + LATE_BY),
                )
            };
            while let Ok(request) = server.recv() {
                let index = received;
                received += 1;
                let request = kiapi::common::ApiRequest::decode(request.as_slice()).unwrap();
                let message = request.message.unwrap();
                let name = message.type_url.rsplit('.').next().unwrap().to_string();
                observed.lock().unwrap().push(name.clone());
                let mut response = kiapi::common::ApiResponse {
                    status: Some(kiapi::common::ApiResponseStatus {
                        status: kiapi::common::ApiStatusCode::AsOk as i32,
                        ..Default::default()
                    }),
                    ..Default::default()
                };
                match name.as_str() {
                    "GetOpenDocuments" => {
                        let mut doc = target.clone();
                        if mutated && matches!(scenario, Scenario::TargetChanged) {
                            doc.identifier = Some(
                                kiapi::common::types::document_specifier::Identifier::BoardFilename(
                                    "other.kicad_pcb".into(),
                                ),
                            );
                        }
                        response.message = Some(pack_any(
                            &kiapi::common::commands::GetOpenDocumentsResponse {
                                documents: vec![doc],
                            },
                            "kiapi.common.commands.GetOpenDocumentsResponse",
                        ));
                    }
                    "SaveDocumentToString" => {
                        let command = kiapi::common::commands::SaveDocumentToString::decode(
                            message.value.as_slice(),
                        )
                        .unwrap();
                        assert_eq!(command.document, Some(target.clone()));
                        let fixture = include_str!(
                            "../../konnect-sexp/tests/fixtures/gr_poly_outline.kicad_pcb"
                        );
                        let contents =
                            if mutated && (!dropped || matches!(scenario, Scenario::Changed)) {
                                format!("{fixture}\n; changed")
                            } else {
                                fixture.into()
                            };
                        if mutated && matches!(scenario, Scenario::ObserveFailed) {
                            response.status = None;
                        }
                        response.message = Some(pack_any(
                            &kiapi::common::commands::SavedDocumentResponse {
                                document: if mutated && matches!(scenario, Scenario::WrongSnapshot)
                                {
                                    None
                                } else {
                                    Some(target.clone())
                                },
                                contents,
                            },
                            "kiapi.common.commands.SavedDocumentResponse",
                        ));
                    }
                    "BeginCommit" => {
                        if matches!(scenario, Scenario::BeginLate) {
                            hold_until_late(index);
                        }
                        response.message = Some(pack_any(
                            &kiapi::common::commands::BeginCommitResponse {
                                id: Some(kiapi::common::types::Kiid {
                                    value: "known-commit".into(),
                                }),
                            },
                            "kiapi.common.commands.BeginCommitResponse",
                        ))
                    }
                    "Ping" => {
                        mutated = true;
                        if matches!(scenario, Scenario::Exhausted) {
                            // Not within the receive timeout, and not within
                            // the budget after it either.
                            hold_until(
                                wait_of(index).map(|wait| wait.started + limits.window() + LATE_BY),
                            );
                        } else if !matches!(scenario, Scenario::Success | Scenario::PublishLate) {
                            hold_until_late(index);
                        }
                        if matches!(scenario, Scenario::Malformed) {
                            response.status = None;
                        }
                    }
                    "EndCommit" => {
                        let command =
                            kiapi::common::commands::EndCommit::decode(message.value.as_slice())
                                .unwrap();
                        assert_eq!(command.id.unwrap().value, "known-commit");
                        observed
                            .lock()
                            .unwrap()
                            .push(format!("action:{}", command.action));
                        if matches!(scenario, Scenario::PublishLate) {
                            hold_until_late(index);
                        }
                        if matches!(scenario, Scenario::CleanupSlow) {
                            // The drop is answered only once the deadline it
                            // was sent under has passed.
                            hold_until(wait_of(index).map(|wait| {
                                wait.deadline.unwrap_or(wait.started + limits.window()) + LATE_BY
                            }));
                        }
                        if matches!(scenario, Scenario::DropFailed) {
                            response.status.as_mut().unwrap().status =
                                kiapi::common::ApiStatusCode::AsBadRequest as i32;
                        } else if command.action
                            == kiapi::common::commands::CommitAction::CmaDrop as i32
                        {
                            dropped = true;
                        }
                        response.message = Some(pack_any(
                            &kiapi::common::commands::EndCommitResponse {},
                            "kiapi.common.commands.EndCommitResponse",
                        ));
                    }
                    other => panic!("unexpected {other}"),
                }
                if server.send(response.encode_to_vec().as_slice()).is_err() {
                    break;
                }
            }
        });
        let mut client = KiCadIpcClient::new(address);
        client.receive_waits = Some(waits.clone());
        let result = client.run_commit_recovering_with_limits(
            document,
            "test",
            |client| {
                client.send_command(
                    &kiapi::common::commands::Ping {},
                    "kiapi.common.commands.Ping",
                )?;
                Ok(())
            },
            limits.receive_timeout,
            limits.budget,
        );
        finished.store(true, std::sync::atomic::Ordering::SeqCst);
        control.close();
        worker.join().unwrap();
        let calls = calls.lock().unwrap().clone();
        let waits = waits.lock().unwrap().clone();
        assert_waits_honour_the_budget(scenario, limits, &waits);
        (result, calls, waits)
    }

    #[test]
    fn bounded_recovery_success_and_late_abort() {
        let (result, calls, _) = exercise(Scenario::Success);
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(calls.iter().filter(|s| s.starts_with("action:")).count(), 1);
        assert!(calls.contains(&format!(
            "action:{}",
            kiapi::common::commands::CommitAction::CmaCommit as i32
        )));
        let (result, calls, _) = exercise(Scenario::Late);
        let failure = IpcFailure::from_error(result.unwrap_err());
        assert!(
            matches!(failure, IpcFailure::Recovered(_)),
            "{failure:?}; {calls:?}"
        );
        assert_eq!(calls.iter().filter(|s| *s == "Ping").count(), 1);
        assert!(calls.contains(&format!(
            "action:{}",
            kiapi::common::commands::CommitAction::CmaDrop as i32
        )));
        assert!(!calls.contains(&format!(
            "action:{}",
            kiapi::common::commands::CommitAction::CmaCommit as i32
        )));
        assert_eq!(
            calls
                .iter()
                .filter(|s| *s == "SaveDocumentToString")
                .count(),
            2
        );
    }

    #[test]
    fn bounded_recovery_never_claims_unproven_rollback() {
        for scenario in [
            Scenario::Exhausted,
            Scenario::DropFailed,
            Scenario::Changed,
            Scenario::TargetChanged,
            Scenario::Malformed,
            Scenario::PublishLate,
            Scenario::CleanupSlow,
            Scenario::WrongSnapshot,
            Scenario::ObserveFailed,
            Scenario::BeginLate,
        ] {
            // `exercise` has already held every wait of the batch to the
            // shared budget; what is left is what the batch concluded.
            let (result, calls, _) = exercise(scenario);
            let failure = IpcFailure::from_error(result.unwrap_err());
            assert!(
                matches!(failure, IpcFailure::Uncertain(_)),
                "{scenario:?}: {failure:?}"
            );
            if matches!(
                scenario,
                Scenario::Exhausted
                    | Scenario::TargetChanged
                    | Scenario::Malformed
                    | Scenario::BeginLate
            ) {
                assert!(!calls.iter().any(|s| s == "EndCommit"));
            }
            if matches!(scenario, Scenario::PublishLate) {
                assert!(!calls.contains(&format!(
                    "action:{}",
                    kiapi::common::commands::CommitAction::CmaDrop as i32
                )));
            }
        }
    }

    /// The proxy forwards an actual mutation to KiCad, then withholds ONLY
    /// that reply. The rollback must restore actual serialized live state.
    #[test]
    #[ignore = "requires KONNECT_LIVE_RECOVERY_BOARD (disposable open PCB) and enabled KiCad API"]
    fn bounded_recovery_live_delayed_create_restores_snapshot() {
        let board = PathBuf::from(
            std::env::var("KONNECT_LIVE_RECOVERY_BOARD").expect("disposable board path required"),
        );
        let real_address = std::env::var("KICAD_API_SOCKET")
            .ok()
            .or_else(crate::socket::detect_ipc_address)
            .expect("KiCad IPC address required");
        let server = nng::Socket::new(nng::Protocol::Rep0).unwrap();
        let address = format!("inproc://live-recovery-{}", std::process::id());
        server.listen(&address).unwrap();
        let control = server.clone();
        let worker = std::thread::spawn(move || {
            while let Ok(request) = server.recv() {
                let envelope = kiapi::common::ApiRequest::decode(request.as_slice()).unwrap();
                let mutation = envelope
                    .message
                    .as_ref()
                    .is_some_and(|m| m.type_url.ends_with("CreateItems"));
                let upstream = nng::Socket::new(nng::Protocol::Req0).unwrap();
                upstream
                    .set_opt::<nng::options::RecvTimeout>(Some(Duration::from_secs(5)))
                    .unwrap();
                upstream
                    .set_opt::<nng::options::SendTimeout>(Some(Duration::from_secs(5)))
                    .unwrap();
                upstream.dial(&real_address).unwrap();
                upstream.send(request.as_slice()).unwrap();
                let response = upstream.recv().unwrap();
                if mutation {
                    std::thread::sleep(Duration::from_millis(700));
                }
                if server.send(response.as_slice()).is_err() {
                    break;
                }
            }
        });
        let client = KiCadIpcClient::new(address);
        let outcome = (|| -> Result<()> {
            let document = client.find_open_board(&board)?;
            let before = client.recovery_snapshot_in(document.clone())?;
            let track = crate::builders::build_track("", 0, "F.Cu", 0.25, 5.0, 5.0, 6.0, 5.0);
            let result = client.run_commit_recovering_with_limits(
                document.clone(),
                "recovery regression",
                |client| {
                    client.create_items_in(
                        document.clone(),
                        vec![pack_any(&track, "kiapi.board.types.Track")],
                    )?;
                    Ok(())
                },
                Duration::from_millis(500),
                Duration::from_secs(5),
            );
            let error = match result {
                Err(error) => error,
                Ok(()) => anyhow::bail!("the proxy's late response did not abort the batch"),
            };
            anyhow::ensure!(
                error.downcast_ref::<IpcBatchRecovered>().is_some(),
                "{error:#}"
            );
            anyhow::ensure!(
                client.recovery_snapshot_in(document)? == before,
                "live board was not restored"
            );
            Ok(())
        })();
        control.close();
        worker.join().unwrap();
        outcome.unwrap();
    }
}

#[cfg(test)]
mod diagnostic_tests {
    use super::*;

    #[test]
    fn receive_timeout_is_typed_unknown_not_unreachable() {
        use nng::options::Options;
        let socket = nng::Socket::new(nng::Protocol::Rep0).unwrap();
        let address = format!("inproc://timeout-marker-{}", std::process::id());
        socket.listen(&address).unwrap();
        socket
            .set_opt::<nng::options::RecvTimeout>(Some(std::time::Duration::from_secs(2)))
            .unwrap();
        let worker = std::thread::spawn(move || {
            let _request = socket.recv().unwrap();
            std::thread::sleep(std::time::Duration::from_millis(100));
        });
        let error = KiCadIpcClient::new(address)
            .send_command_within(
                &kiapi::common::commands::Ping {},
                "kiapi.common.commands.Ping",
                std::time::Duration::from_millis(20),
            )
            .unwrap_err();
        assert!(error.downcast_ref::<IpcOutcomeUnknown>().is_some());
        assert!(!is_transport_unreachable(&error));
        assert!(matches!(
            IpcFailure::from_error(error),
            IpcFailure::Uncertain(_)
        ));
        worker.join().unwrap();
    }

    #[test]
    fn dial_failure_does_not_expose_endpoint_secrets() {
        let endpoint = "tcp://user:secret@127.0.0.1:1?token=hidden#detail";
        let client = KiCadIpcClient::new(endpoint);
        let error = client
            .send_command(
                &kiapi::common::commands::Ping {},
                "kiapi.common.commands.Ping",
            )
            .expect_err("the deliberately unusable endpoint must not answer");
        let diagnostic = format!("{error:#}");

        assert!(diagnostic.contains("[redacted]"), "{diagnostic}");
        assert!(!diagnostic.contains("secret"), "{diagnostic}");
        assert!(!diagnostic.contains("hidden"), "{diagnostic}");
    }

    #[test]
    fn each_dial_error_maps_to_the_reason_whose_fix_applies() {
        use UnreachableReason::*;
        let cases = [
            (nng::Error::ConnectionRefused, NoListener),
            (nng::Error::EntryNotFound, NoListener),
            (nng::Error::PermissionDenied, AccessDenied),
            (nng::Error::TimedOut, HandshakeFailed),
            (nng::Error::Closed, HandshakeFailed),
            (nng::Error::ConnectionShutdown, HandshakeFailed),
            (nng::Error::ConnectionReset, HandshakeFailed),
            (nng::Error::ConnectionAborted, HandshakeFailed),
            (nng::Error::Protocol, HandshakeFailed),
            (nng::Error::AddressInvalid, TransportError),
            (nng::Error::OutOfMemory, TransportError),
        ];
        for (error, expected) in cases {
            assert_eq!(
                UnreachableReason::from_dial_error(error),
                expected,
                "{error:?}"
            );
        }
    }

    #[test]
    fn every_reason_has_a_distinct_name_and_its_own_explanation() {
        use UnreachableReason::*;
        let all = [
            NotConfigured,
            NoListener,
            AccessDenied,
            HandshakeFailed,
            TransportError,
        ];
        let names: std::collections::HashSet<_> = all.iter().map(|r| r.as_str()).collect();
        let explanations: std::collections::HashSet<_> =
            all.iter().map(|r| r.explanation()).collect();
        assert_eq!(names.len(), all.len());
        assert_eq!(explanations.len(), all.len());
        assert!(AccessDenied
            .explanation()
            .contains("same operating-system user"));
    }

    #[test]
    fn an_unconfigured_client_reports_not_configured() {
        let mut client = KiCadIpcClient::new("");
        client.socket_path.clear();
        let outcome = client.ping_outcome();
        assert!(!outcome.is_responsive());
        assert_eq!(
            outcome.failure_kind(),
            Some("not_configured"),
            "{outcome:?}"
        );
        assert!(!client.ping().unwrap());
    }

    #[test]
    fn the_reason_is_read_from_the_marker_never_from_the_text() {
        let lookalike =
            anyhow::anyhow!("Cannot connect to KiCad IPC at ipc://x: Permission denied");
        assert_eq!(unreachable_reason(&lookalike), None);

        let marked = unreachable_error(UnreachableReason::AccessDenied, "refused")
            .context("outer context")
            .context("outermost context");
        assert_eq!(
            unreachable_reason(&marked),
            Some(UnreachableReason::AccessDenied)
        );
        assert!(is_transport_unreachable(&marked));
    }

    #[test]
    fn a_marker_built_the_old_way_still_classifies_as_unreachable() {
        // `TransportUnreachable` stays a constructible unit struct (#535
        // review): code that builds one without a reason must still compile
        // and still be treated as unreachable, just unclassified.
        let bare = anyhow::Error::new(TransportUnreachable).context("caller context");
        assert!(is_transport_unreachable(&bare));
        assert!(matches!(
            IpcFailure::from_error(anyhow::Error::new(TransportUnreachable)),
            IpcFailure::Unreachable(_)
        ));
        assert_eq!(
            unreachable_reason(&bare),
            Some(UnreachableReason::TransportError)
        );
    }

    #[test]
    fn a_classified_failure_renders_its_chain_as_a_string_context_did() {
        let error = unreachable_error(UnreachableReason::NoListener, "Cannot connect to KiCad");
        assert_eq!(error.to_string(), "Cannot connect to KiCad");
        assert_eq!(
            format!("{error:#}"),
            "Cannot connect to KiCad: KiCad IPC transport unreachable"
        );
    }
}

#[cfg(test)]
mod document_path_tests {
    use super::*;

    /// An absolute project directory on the platform running the test.
    ///
    /// `Path::is_absolute` is what decides whether a project directory can
    /// place a bare board filename, and a POSIX-rooted path is *not* absolute
    /// on Windows — it is relative to the current drive. Keeping the rule
    /// strict is deliberate; the fixture has to speak the local dialect.
    fn project_dir() -> &'static str {
        if cfg!(windows) {
            r"C:\work\controller"
        } else {
            "/work/controller"
        }
    }

    fn expected_board() -> PathBuf {
        PathBuf::from(project_dir()).join("controller.kicad_pcb")
    }

    fn board_document(
        filename: &str,
        project_path: Option<&str>,
    ) -> kiapi::common::types::DocumentSpecifier {
        kiapi::common::types::DocumentSpecifier {
            r#type: kiapi::common::types::DocumentType::DoctypePcb as i32,
            identifier: Some(
                kiapi::common::types::document_specifier::Identifier::BoardFilename(
                    filename.to_string(),
                ),
            ),
            project: project_path.map(|path| kiapi::common::types::ProjectSpecifier {
                name: "controller".to_string(),
                path: path.to_string(),
            }),
        }
    }

    /// KiCad's documented form: a bare filename plus the project directory.
    #[test]
    fn relative_board_filename_is_resolved_against_project_path() {
        assert_eq!(
            board_document_path(&board_document("controller.kicad_pcb", Some(project_dir())))
                .unwrap(),
            expected_board()
        );
        assert_eq!(
            board_document_identity(&board_document("controller.kicad_pcb", Some(project_dir())))
                .unwrap(),
            expected_board()
        );
    }

    /// The record that used to be dropped. A bare filename with no project
    /// directory names no file on disk, and the old lookup skipped it and then
    /// reported the requested board absent — which is what let a file write
    /// proceed past evidence nobody had read.
    #[test]
    fn a_bare_filename_with_no_project_directory_is_not_an_identity() {
        let reason = board_document_identity(&board_document("controller.kicad_pcb", None))
            .expect_err("a bare filename places no file on disk");

        assert!(reason.contains("controller.kicad_pcb"), "{reason}");
        assert!(reason.contains("no project directory"), "{reason}");
    }

    #[test]
    fn a_relative_project_path_is_not_an_identity() {
        assert!(board_document_identity(&board_document(
            "controller.kicad_pcb",
            Some("controller")
        ))
        .is_err());
    }

    #[test]
    fn an_empty_board_filename_is_not_an_identity() {
        assert!(board_document_identity(&board_document("", Some(project_dir()))).is_err());
        assert!(board_document_identity(&board_document("   ", Some(project_dir()))).is_err());
    }

    #[test]
    fn a_document_with_no_identifier_is_not_an_identity() {
        let document = kiapi::common::types::DocumentSpecifier {
            r#type: kiapi::common::types::DocumentType::DoctypePcb as i32,
            identifier: None,
            project: Some(kiapi::common::types::ProjectSpecifier {
                name: "controller".to_string(),
                path: project_dir().to_string(),
            }),
        };

        assert!(board_document_identity(&document)
            .expect_err("no identifier")
            .contains("no identifier"));
    }

    /// A PCB document identified as something other than a board filename is
    /// a shape Konnect does not model. It is not a board that is absent.
    #[test]
    fn a_non_board_identifier_is_not_an_identity() {
        let document = kiapi::common::types::DocumentSpecifier {
            r#type: kiapi::common::types::DocumentType::DoctypePcb as i32,
            identifier: Some(
                kiapi::common::types::document_specifier::Identifier::SheetPath(
                    kiapi::common::types::SheetPath {
                        path: vec![],
                        path_human_readable: "/".to_string(),
                    },
                ),
            ),
            project: None,
        };

        assert!(board_document_identity(&document).is_err());
    }

    /// A board deleted out from under an open editor still has to compare
    /// equal to itself — `canonicalize` cannot resolve it, so the identity is
    /// normalized lexically instead.
    #[test]
    fn a_missing_path_is_still_comparable_to_itself() {
        assert_eq!(
            comparable_identity(&PathBuf::from(project_dir()).join("./gone.kicad_pcb")).unwrap(),
            comparable_identity(&PathBuf::from(project_dir()).join("sub/../gone.kicad_pcb"))
                .unwrap()
        );
        assert_ne!(
            comparable_identity(&PathBuf::from(project_dir()).join("gone.kicad_pcb")).unwrap(),
            comparable_identity(&PathBuf::from(project_dir()).join("other.kicad_pcb")).unwrap()
        );
    }

    /// Two paths through a symlink are one board. `canonicalize` is what makes
    /// them compare equal, and losing it would turn a board KiCad *has* open
    /// into one it does not.
    #[test]
    fn a_symlinked_path_resolves_to_the_same_identity() {
        let dir = tempfile::tempdir().unwrap();
        let real = dir.path().join("real.kicad_pcb");
        std::fs::write(&real, "(kicad_pcb)").unwrap();
        let link = dir.path().join("link.kicad_pcb");
        #[cfg(unix)]
        std::os::unix::fs::symlink(&real, &link).unwrap();
        #[cfg(not(unix))]
        std::fs::copy(&real, &link).unwrap();

        #[cfg(unix)]
        assert_eq!(
            comparable_identity(&real).unwrap(),
            comparable_identity(&link).unwrap()
        );
    }

    #[test]
    fn first_duplicate_finds_a_repeated_identity() {
        let a = PathBuf::from(project_dir()).join("a.kicad_pcb");
        let b = PathBuf::from(project_dir()).join("b.kicad_pcb");

        assert_eq!(first_duplicate(&[&a, &b]), None);
        assert_eq!(first_duplicate(&[&a, &b, &a]), Some(&a));
    }
}
#[cfg(test)]
mod footprint_graphics_tests {
    use super::*;
    use prost::Message;

    fn build(
        graphics: &[IpcGraphicDefinition],
        x: f64,
        y: f64,
        rotation: f64,
    ) -> kiapi::board::types::FootprintInstance {
        let any = KiCadIpcClient::build_footprint_item(
            "Lib:Fp",
            "R1",
            "R",
            &[],
            graphics,
            &crate::types::IpcFieldPlacement::default(),
            x,
            y,
            rotation,
            "F.Cu",
        )
        .unwrap();
        kiapi::board::types::FootprintInstance::decode(any.value.as_slice()).unwrap()
    }

    fn shapes(
        fp: &kiapi::board::types::FootprintInstance,
    ) -> Vec<kiapi::board::types::BoardGraphicShape> {
        fp.definition
            .as_ref()
            .unwrap()
            .items
            .iter()
            .filter(|any| any.type_url.ends_with("BoardGraphicShape"))
            .map(|any| {
                kiapi::board::types::BoardGraphicShape::decode(any.value.as_slice()).unwrap()
            })
            .collect()
    }

    fn texts(fp: &kiapi::board::types::FootprintInstance) -> Vec<kiapi::board::types::BoardText> {
        fp.definition
            .as_ref()
            .unwrap()
            .items
            .iter()
            .filter(|any| any.type_url.ends_with("BoardText"))
            .map(|any| kiapi::board::types::BoardText::decode(any.value.as_slice()).unwrap())
            .collect()
    }

    /// Courtyard rect + silk line + fab text at rotation 90 must come out on
    /// their own layers, at absolute board coordinates rotated with the part.
    ///
    /// transform_pad at 90°: (lx, ly) → (x + ly, y − lx).
    #[test]
    fn rotation_90_pretransforms_graphics_to_absolute_board_space() {
        let graphics = vec![
            IpcGraphicDefinition::Rect {
                start: (-1.0, -2.0),
                end: (1.0, 2.0),
                layer: "F.CrtYd".to_string(),
                width: 0.05,
                filled: false,
            },
            IpcGraphicDefinition::Line {
                start: (-1.0, 0.0),
                end: (1.0, 0.0),
                layer: "F.SilkS".to_string(),
                width: 0.12,
            },
            IpcGraphicDefinition::Text {
                text: "hello".to_string(),
                position: (0.0, 2.0),
                rotation: 0.0,
                layer: "F.Fab".to_string(),
                size: 0.5,
                stroke_width_mm: 0.075,
            },
        ];
        let fp = build(&graphics, 100.0, 50.0, 90.0);

        let shapes = shapes(&fp);
        assert_eq!(shapes.len(), 2);

        // The rectangle stays axis-aligned at a cardinal rotation: corners
        // (-1,-2) → (98, 51) and (1,2) → (102, 49), re-normalized so the
        // top-left really is top-left.
        let rect = &shapes[0];
        assert_eq!(rect.layer, kiapi::board::types::BoardLayer::BlFCrtYd as i32);
        let geometry = rect.shape.as_ref().unwrap().geometry.as_ref().unwrap();
        let kiapi::common::types::graphic_shape::Geometry::Rectangle(r) = geometry else {
            panic!("expected Rectangle geometry, got {geometry:?}");
        };
        assert_eq!(r.top_left.unwrap().x_nm, 98_000_000);
        assert_eq!(r.top_left.unwrap().y_nm, 49_000_000);
        assert_eq!(r.bottom_right.unwrap().x_nm, 102_000_000);
        assert_eq!(r.bottom_right.unwrap().y_nm, 51_000_000);

        // Silk line (-1,0)→(1,0) rotates to (100,51)→(100,49).
        let line = &shapes[1];
        assert_eq!(line.layer, kiapi::board::types::BoardLayer::BlFSilkS as i32);
        let geometry = line.shape.as_ref().unwrap().geometry.as_ref().unwrap();
        let kiapi::common::types::graphic_shape::Geometry::Segment(s) = geometry else {
            panic!("expected Segment geometry, got {geometry:?}");
        };
        assert_eq!(s.start.unwrap().x_nm, 100_000_000);
        assert_eq!(s.start.unwrap().y_nm, 51_000_000);
        assert_eq!(s.end.unwrap().x_nm, 100_000_000);
        assert_eq!(s.end.unwrap().y_nm, 49_000_000);

        // Fab text at local (0,2) lands at (102, 50) with its angle rotated.
        let texts = texts(&fp);
        assert_eq!(texts.len(), 1);
        let text = texts[0].text.as_ref().unwrap();
        assert_eq!(
            texts[0].layer,
            kiapi::board::types::BoardLayer::BlFFab as i32
        );
        assert_eq!(text.position.unwrap().x_nm, 102_000_000);
        assert_eq!(text.position.unwrap().y_nm, 50_000_000);
        assert_eq!(
            text.attributes
                .as_ref()
                .unwrap()
                .angle
                .unwrap()
                .value_degrees,
            90.0
        );
    }

    /// At 180° the text would read upside down; KiCAD keeps labels readable by
    /// flipping such angles 180°, and so does the emitted child.
    #[test]
    fn text_angles_are_kept_readable() {
        let graphics = vec![IpcGraphicDefinition::Text {
            text: "hello".to_string(),
            position: (0.0, 0.0),
            rotation: 0.0,
            layer: "F.Fab".to_string(),
            size: 0.5,
            stroke_width_mm: 0.075,
        }];
        let fp = build(&graphics, 0.0, 0.0, 180.0);
        let texts = texts(&fp);
        assert_eq!(
            texts[0]
                .text
                .as_ref()
                .unwrap()
                .attributes
                .as_ref()
                .unwrap()
                .angle
                .unwrap()
                .value_degrees,
            0.0
        );
    }

    /// The Rectangle protobuf message is axis-aligned by construction, so a
    /// non-cardinal rotation must degrade the rect to its four rotated corners
    /// as a polygon — mirroring EDA_SHAPE::Rotate.
    #[test]
    fn non_cardinal_rotation_emits_rect_as_polygon() {
        let graphics = vec![IpcGraphicDefinition::Rect {
            start: (-1.0, -1.0),
            end: (1.0, 1.0),
            layer: "F.CrtYd".to_string(),
            width: 0.05,
            filled: false,
        }];
        let fp = build(&graphics, 0.0, 0.0, 45.0);
        let shapes = shapes(&fp);
        assert_eq!(shapes.len(), 1);
        let geometry = shapes[0].shape.as_ref().unwrap().geometry.as_ref().unwrap();
        let kiapi::common::types::graphic_shape::Geometry::Polygon(poly) = geometry else {
            panic!("expected Polygon geometry for a 45-degree rect, got {geometry:?}");
        };
        let outline = poly.polygons[0].outline.as_ref().unwrap();
        assert!(outline.closed);
        assert_eq!(outline.nodes.len(), 4);
        // Corner (-1,-1) at 45°: bx = -cos45 - sin45 = -√2, by = sin45 - cos45 = 0.
        let first = match outline.nodes[0].geometry.as_ref().unwrap() {
            kiapi::common::types::poly_line_node::Geometry::Point(p) => p,
            other => panic!("expected Point node, got {other:?}"),
        };
        let sqrt2_nm = (std::f64::consts::SQRT_2 * 1_000_000.0) as i64;
        assert!((first.x_nm + sqrt2_nm).abs() < 10, "x={}", first.x_nm);
        assert!(first.y_nm.abs() < 10, "y={}", first.y_nm);
    }

    /// A circle's radius survives rotation via the circumference-point
    /// encoding.
    #[test]
    fn circle_center_rotates_and_radius_is_preserved() {
        let graphics = vec![IpcGraphicDefinition::Circle {
            center: (1.0, 0.0),
            end: (1.5, 0.0),
            layer: "F.Fab".to_string(),
            width: 0.1,
            filled: true,
        }];
        let fp = build(&graphics, 10.0, 10.0, 90.0);
        let shapes = shapes(&fp);
        let geometry = shapes[0].shape.as_ref().unwrap().geometry.as_ref().unwrap();
        let kiapi::common::types::graphic_shape::Geometry::Circle(c) = geometry else {
            panic!("expected Circle geometry, got {geometry:?}");
        };
        // Center (1,0) at 90° around (10,10): (10, 9).
        assert_eq!(c.center.unwrap().x_nm, 10_000_000);
        assert_eq!(c.center.unwrap().y_nm, 9_000_000);
        // Radius 0.5 mm regardless of rotation.
        assert_eq!(
            c.radius_point.unwrap().x_nm - c.center.unwrap().x_nm,
            500_000
        );
    }

    /// #117 guard for the pad path: the same PST_NORMAL rule that broke
    /// `add_via` applies to every pad we build, including the back-side case
    /// that B.Cu placement (#115) will eventually exercise.
    #[test]
    fn pad_stacks_are_unpackable_on_both_sides() {
        use crate::builders::tests::assert_normal_padstack_is_unpackable;

        let pad = |layer: &str| IpcPadDefinition {
            number: "1".to_string(),
            pad_type: "smd".to_string(),
            shape: "rect".to_string(),
            x: 0.0,
            y: 0.0,
            size_x: 1.0,
            size_y: 1.0,
            layers: vec![layer.to_string()],
            drill_x: None,
            drill_y: None,
            drill_oval: false,
            roundrect_ratio: 0.0,
            zone_connection: None,
            thermal: Default::default(),
            custom: None,
            rotation: 0.0,
            margins: Default::default(),
        };

        for layer in ["F.Cu", "B.Cu"] {
            let any = KiCadIpcClient::build_footprint_item(
                "Lib:Fp",
                "R1",
                "R",
                &[pad(layer)],
                &[],
                &crate::types::IpcFieldPlacement::default(),
                10.0,
                10.0,
                0.0,
                "F.Cu",
            )
            .unwrap();
            let fp = kiapi::board::types::FootprintInstance::decode(any.value.as_slice()).unwrap();
            let pad_any = fp
                .definition
                .as_ref()
                .unwrap()
                .items
                .iter()
                .find(|any| any.type_url.ends_with("types.Pad"))
                .expect("pad item");
            let decoded = kiapi::board::types::Pad::decode(pad_any.value.as_slice()).unwrap();
            assert_normal_padstack_is_unpackable(
                decoded.pad_stack.as_ref().expect("pad_stack"),
                &format!("build_footprint_item pad on {layer}"),
            );
        }
    }

    /// A `Dwgs.User` graphic is ordinary, official-library content and must
    /// place — this is the exact shape that terminated KiCAD 10.0.5 in #237,
    /// via `Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal`
    /// (two such children) and
    /// `Connector:BJB_Pico_46.110.1001_Receptacle_Horizontal` (eight).
    #[test]
    fn user_layer_graphics_reach_kicad_on_their_real_layer() {
        let graphics = vec![
            IpcGraphicDefinition::Line {
                start: (0.0, 0.0),
                end: (1.0, 0.0),
                layer: "Dwgs.User".to_string(),
                width: 0.1,
            },
            IpcGraphicDefinition::Text {
                text: "PCB Edge".to_string(),
                position: (0.0, 3.1),
                rotation: 0.0,
                layer: "Dwgs.User".to_string(),
                size: 1.0,
                stroke_width_mm: 0.15,
            },
        ];
        let any = KiCadIpcClient::build_footprint_item(
            "Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal",
            "J1",
            "USB_C",
            &[],
            &graphics,
            &crate::types::IpcFieldPlacement::default(),
            100.0,
            100.0,
            0.0,
            "F.Cu",
        )
        .expect("a Dwgs.User graphic must place");

        let fp = kiapi::board::types::FootprintInstance::decode(any.value.as_slice()).unwrap();
        let undefined = kiapi::board::types::BoardLayer::BlUndefined as i32;
        let drawings = kiapi::board::types::BoardLayer::BlDwgsUser as i32;
        let mut seen = 0;
        for item in &fp.definition.as_ref().unwrap().items {
            let layer = if item.type_url.ends_with("BoardGraphicShape") {
                kiapi::board::types::BoardGraphicShape::decode(item.value.as_slice())
                    .unwrap()
                    .layer
            } else if item.type_url.ends_with("BoardText") {
                kiapi::board::types::BoardText::decode(item.value.as_slice())
                    .unwrap()
                    .layer
            } else {
                continue;
            };
            if layer == drawings {
                seen += 1;
            }
            assert_ne!(
                layer, undefined,
                "no child may carry BL_UNDEFINED — KiCAD crashes on it, it does not refuse it"
            );
        }
        assert_eq!(seen, 2, "both Dwgs.User children must survive");
    }

    /// And a layer this build genuinely cannot represent is refused before any
    /// item is constructed, rather than silently downgraded to `BL_UNDEFINED`.
    ///
    /// Widening `layer_from_name` fixed the layers KiCAD 10 has today; this is
    /// what stops the next one KiCAD adds from crashing it again.
    #[test]
    fn an_unmappable_layer_refuses_the_whole_footprint() {
        let build = |pads: &[IpcPadDefinition], graphics: &[IpcGraphicDefinition], layer: &str| {
            KiCadIpcClient::build_footprint_item(
                "Lib:Fp",
                "R1",
                "R",
                pads,
                graphics,
                &crate::types::IpcFieldPlacement::default(),
                0.0,
                0.0,
                0.0,
                layer,
            )
        };

        let graphic = vec![IpcGraphicDefinition::Line {
            start: (0.0, 0.0),
            end: (1.0, 1.0),
            layer: "In99.Cu".to_string(),
            width: 0.1,
        }];
        let error = format!(
            "{:#}",
            build(&[], &graphic, "F.Cu").expect_err("graphic layer")
        );
        assert!(error.contains("In99.Cu"), "{error}");
        assert!(error.contains("fp_line"), "{error}");

        let pad = vec![IpcPadDefinition {
            number: "1".to_string(),
            pad_type: "smd".to_string(),
            shape: "rect".to_string(),
            x: 0.0,
            y: 0.0,
            size_x: 1.0,
            size_y: 1.0,
            layers: vec!["Nope.Cu".to_string()],
            drill_x: None,
            drill_y: None,
            drill_oval: false,
            roundrect_ratio: 0.0,
            zone_connection: None,
            thermal: Default::default(),
            custom: None,
            rotation: 0.0,
            margins: Default::default(),
        }];
        let error = format!("{:#}", build(&pad, &[], "F.Cu").expect_err("pad layer"));
        assert!(error.contains("Nope.Cu"), "{error}");

        let error = format!(
            "{:#}",
            build(&[], &[], "Middle.Cu").expect_err("root layer")
        );
        assert!(error.contains("Middle.Cu"), "{error}");

        // The wildcards KiCAD itself writes are expanded, not mapped, so they
        // must keep working.
        let through_hole = vec![IpcPadDefinition {
            layers: vec!["*.Cu".to_string(), "*.Mask".to_string()],
            ..pad[0].clone()
        }];
        assert!(build(&through_hole, &[], "F.Cu").is_ok());

        // An unknown pad shape used to go out as a rectangle.
        let hexagon = vec![IpcPadDefinition {
            shape: "hexagon".to_string(),
            layers: vec!["F.Cu".to_string()],
            ..pad[0].clone()
        }];
        let error = format!(
            "{:#}",
            build(&hexagon, &[], "F.Cu").expect_err("unknown shape")
        );
        assert!(error.contains("pad shape 'hexagon'"), "{error}");

        // `custom` and its primitives travel together or not at all.
        let custom = crate::IpcCustomPad {
            anchor: crate::IpcCustomPadAnchor::Rect,
            primitives: vec![crate::IpcPadPrimitive::Polygon {
                points: vec![(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)],
                width: 0.0,
                filled: true,
            }],
        };
        let bare = vec![IpcPadDefinition {
            shape: "custom".to_string(),
            layers: vec!["F.Cu".to_string()],
            ..pad[0].clone()
        }];
        let error = format!(
            "{:#}",
            build(&bare, &[], "F.Cu").expect_err("no primitives")
        );
        assert!(error.contains("has no primitives"), "{error}");
        let mislabelled = vec![IpcPadDefinition {
            shape: "rect".to_string(),
            layers: vec!["F.Cu".to_string()],
            custom: Some(custom.clone()),
            ..pad[0].clone()
        }];
        let error = format!(
            "{:#}",
            build(&mislabelled, &[], "F.Cu").expect_err("mislabelled")
        );
        assert!(error.contains("carries custom primitives"), "{error}");
        let degenerate = vec![IpcPadDefinition {
            custom: Some(crate::IpcCustomPad {
                primitives: vec![crate::IpcPadPrimitive::Segment {
                    start: (0.0, 0.0),
                    end: (f64::NAN, 0.0),
                    width: 0.1,
                }],
                ..custom.clone()
            }),
            ..bare[0].clone()
        }];
        let error = format!("{:#}", build(&degenerate, &[], "F.Cu").expect_err("NaN"));
        assert!(error.contains("not a finite coordinate"), "{error}");
        let zero_anchor = vec![IpcPadDefinition {
            size_x: 0.0,
            custom: Some(custom.clone()),
            ..bare[0].clone()
        }];
        let error = format!(
            "{:#}",
            build(&zero_anchor, &[], "F.Cu").expect_err("anchor")
        );
        assert!(error.contains("invalid anchor size"), "{error}");
        let good = vec![IpcPadDefinition {
            custom: Some(custom),
            ..bare[0].clone()
        }];
        assert!(build(&good, &[], "F.Cu").is_ok());
    }

    /// A primitive KiCad reports that the builder could not have sent is
    /// named, not approximated, by the readback converter.
    #[test]
    fn pad_primitive_readback_refuses_what_it_cannot_describe() {
        use crate::builders;
        use kiapi::common::types::{graphic_shape::Geometry, GraphicBezierAttributes};
        let mut bezier = builders::pad_primitive(&crate::IpcPadPrimitive::Segment {
            start: (0.0, 0.0),
            end: (1.0, 0.0),
            width: 0.1,
        });
        bezier.shape.as_mut().unwrap().geometry =
            Some(Geometry::Bezier(GraphicBezierAttributes::default()));
        let error = builders::pad_primitive_from_proto(&bezier).unwrap_err();
        assert!(error.to_string().contains("bezier"), "{error}");

        let mut rounded = builders::pad_primitive(&crate::IpcPadPrimitive::Rect {
            start: (0.0, 0.0),
            end: (1.0, 1.0),
            width: 0.0,
            filled: true,
        });
        if let Some(Geometry::Rectangle(rect)) = rounded.shape.as_mut().unwrap().geometry.as_mut() {
            rect.corner_radius = Some(builders::distance(0.1));
        }
        let error = builders::pad_primitive_from_proto(&rounded).unwrap_err();
        assert!(error.to_string().contains("rounded-rectangle"), "{error}");
    }

    /// `mm_to_nm` rounds as KiCad's parser does; truncation lost a nanometre
    /// on ordinary library values.
    #[test]
    fn millimetres_round_to_the_nearest_nanometre() {
        use crate::builders;
        assert_eq!(builders::mm_to_nm(0.254289), 254_289);
        assert_eq!(builders::mm_to_nm(-0.254289), -254_289);
        assert_eq!(builders::mm_to_nm(0.1), 100_000);
    }
}

#[cfg(test)]
mod footprint_graphic_tests {
    use super::*;
    use crate::builders;
    use crate::transform::Xform;

    /// A footprint at (100, 100) rotated `angle` degrees, carrying `items`.
    fn instance(
        angle: f64,
        items: Vec<prost_types::Any>,
    ) -> kiapi::board::types::FootprintInstance {
        kiapi::board::types::FootprintInstance {
            position: Some(builders::vec2(100.0, 100.0)),
            orientation: Some(kiapi::common::types::Angle {
                value_degrees: angle,
            }),
            definition: Some(kiapi::board::types::Footprint {
                items,
                ..Default::default()
            }),
            ..Default::default()
        }
    }

    #[test]
    fn frame_reports_anchor_and_orientation() {
        let ((x, y), angle) = footprint_frame(&instance(90.0, vec![]));
        assert_eq!(
            (x, y),
            (builders::mm_to_nm(100.0), builders::mm_to_nm(100.0))
        );
        assert_eq!(angle, 90.0);
    }

    #[test]
    fn frame_defaults_to_the_origin_unrotated() {
        let fp = kiapi::board::types::FootprintInstance::default();
        assert_eq!(footprint_frame(&fp), ((0, 0), 0.0));
    }

    #[test]
    fn geometry_kind_names_each_shape() {
        use kiapi::common::types::graphic_shape::Geometry;
        let poly = builders::board_polygon("F.SilkS", 0.1, true, &[vec![(0.0, 0.0)]]);
        let seg = builders::board_segment("F.SilkS", 0.1, 0.0, 0.0, 1.0, 0.0);
        let of = |s: &kiapi::board::types::BoardGraphicShape| -> &'static str {
            geometry_kind(s.shape.as_ref().unwrap().geometry.as_ref().unwrap())
        };
        assert_eq!(of(&poly), "polygon");
        assert_eq!(of(&seg), "segment");
        // The remaining names are not decoration: `replace_polygon_outline`
        // interpolates this string into the refusal a caller reads when they
        // aim a vertex list at the wrong graphic. A wrong name there sends
        // someone looking for a shape that isn't the one they picked.
        assert_eq!(
            of(&builders::board_rectangle(
                "F.SilkS", 0.1, 0.0, 0.0, 1.0, 1.0, false
            )),
            "rectangle"
        );
        assert_eq!(
            of(&builders::board_circle(
                "F.SilkS", 0.1, 0.0, 0.0, 1.0, false
            )),
            "circle"
        );
        assert_eq!(
            of(&builders::board_arc(
                "F.SilkS", 0.1, 0.0, 0.0, 1.0, 1.0, 2.0, 0.0
            )),
            "arc"
        );
        // Exhaustiveness is enforced by the match, not by listing every arm here.
        let _ = |g: &Geometry| geometry_kind(g);
    }

    #[test]
    fn geometry_points_reads_a_polygon_outline_in_order() {
        let poly = builders::board_polygon(
            "F.SilkS",
            0.1,
            true,
            &[vec![(13.9, -0.5), (13.9, 0.5), (13.0, 0.0)]],
        );
        let pts = geometry_points(poly.shape.as_ref().unwrap().geometry.as_ref().unwrap());
        assert_eq!(
            pts,
            vec![
                (builders::mm_to_nm(13.9), builders::mm_to_nm(-0.5)),
                (builders::mm_to_nm(13.9), builders::mm_to_nm(0.5)),
                (builders::mm_to_nm(13.0), builders::mm_to_nm(0.0)),
            ]
        );
    }

    #[test]
    fn geometry_points_reads_a_segment_as_start_then_end() {
        let seg = builders::board_segment("F.SilkS", 0.1, -19.0, 0.0, -17.0, 0.0);
        let pts = geometry_points(seg.shape.as_ref().unwrap().geometry.as_ref().unwrap());
        assert_eq!(
            pts,
            vec![
                (builders::mm_to_nm(-19.0), builders::mm_to_nm(0.0)),
                (builders::mm_to_nm(-17.0), builders::mm_to_nm(0.0)),
            ]
        );
    }

    /// A vertex KiCad did not populate is dropped, not reported as the origin.
    /// (0, 0) is a plausible-looking coordinate, so substituting it turns a
    /// malformed shape into a well-formed one in the wrong place.
    #[test]
    fn geometry_points_omits_a_missing_vertex() {
        let mut seg = builders::board_segment("F.SilkS", 0.1, -19.0, 0.0, -17.0, 0.0);
        match seg
            .shape
            .as_mut()
            .and_then(|s| s.geometry.as_mut())
            .unwrap()
        {
            kiapi::common::types::graphic_shape::Geometry::Segment(s) => s.end = None,
            other => panic!("expected a segment, got {other:?}"),
        }

        let pts = geometry_points(seg.shape.as_ref().unwrap().geometry.as_ref().unwrap());
        assert_eq!(
            pts,
            vec![(builders::mm_to_nm(-19.0), builders::mm_to_nm(0.0))],
            "the absent end is missing from the list, not reported as (0, 0)"
        );
    }

    /// A polygon carrying a cutout or a second outline must be countable, since
    /// both the read and the write path only handle the first outline.
    #[test]
    fn polygon_extent_counts_outlines_and_holes() {
        let simple = builders::board_polygon(
            "F.SilkS",
            0.1,
            true,
            &[vec![(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]],
        );
        let geom = |s: &kiapi::board::types::BoardGraphicShape| {
            s.shape.as_ref().unwrap().geometry.as_ref().unwrap().clone()
        };
        assert_eq!(polygon_extent(&geom(&simple)), (1, 0));

        let two = builders::board_polygon(
            "F.SilkS",
            0.1,
            true,
            &[
                vec![(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)],
                vec![(5.0, 5.0), (6.0, 5.0), (6.0, 6.0)],
            ],
        );
        assert_eq!(polygon_extent(&geom(&two)), (2, 0));

        // A hole on the first outline — what board_polygon never builds.
        let mut holed = simple.clone();
        if let kiapi::common::types::graphic_shape::Geometry::Polygon(ps) = holed
            .shape
            .as_mut()
            .and_then(|s| s.geometry.as_mut())
            .unwrap()
        {
            ps.polygons[0].holes.push(kiapi::common::types::PolyLine {
                nodes: vec![],
                closed: true,
            });
        }
        assert_eq!(polygon_extent(&geom(&holed)), (1, 1));

        // Every other kind reports nothing rather than a misleading 1.
        let seg = builders::board_segment("F.SilkS", 0.1, 0.0, 0.0, 1.0, 0.0);
        assert_eq!(polygon_extent(&geom(&seg)), (0, 0));
    }

    /// The arithmetic both new methods stand on: a footprint-local point
    /// pushed into board space and read back must land where it started, at a
    /// rotation where getting the sign wrong is visible.
    #[test]
    fn local_to_board_and_back_round_trips_under_rotation() {
        let fp = instance(90.0, vec![]);
        let (anchor, angle) = footprint_frame(&fp);

        let to_board = Xform::Rotate {
            cx_nm: 0,
            cy_nm: 0,
            delta_deg: angle,
        };
        let to_local = Xform::Rotate {
            cx_nm: anchor.0,
            cy_nm: anchor.1,
            delta_deg: -angle,
        };

        for &(x_mm, y_mm) in &[(13.5, -0.5), (13.5, 0.5), (12.7, 0.0), (-19.0, 3.25)] {
            let (rx, ry) = to_board.point(builders::mm_to_nm(x_mm), builders::mm_to_nm(y_mm));
            let (bx, by) = (anchor.0 + rx, anchor.1 + ry);
            let (lx, ly) = to_local.point(bx, by);
            assert_eq!(
                (
                    builders::nm_to_mm(lx - anchor.0),
                    builders::nm_to_mm(ly - anchor.1)
                ),
                (x_mm, y_mm),
                "round trip lost ({x_mm}, {y_mm})"
            );
        }
    }
    // ─── replace_polygon_outline: every refusal, and the rebuild ───────────
    //
    // These guards sit between a caller's request and an `UpdateItems` that
    // KiCad applies to a live board. Until this module they were unreachable
    // without a running KiCad, so nothing checked that a refused request
    // leaves the shape alone — which is what a test has to prove, not just
    // that an `Err` comes back.

    fn no_rotation() -> Xform {
        Xform::Rotate {
            cx_nm: 0,
            cy_nm: 0,
            delta_deg: 0.0,
        }
    }

    fn square() -> Vec<(f64, f64)> {
        vec![(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    }

    /// The outline vertices of a polygon shape, in board nanometres.
    fn outline_of(shape: &kiapi::board::types::BoardGraphicShape) -> Vec<(i64, i64)> {
        geometry_points(shape.shape.as_ref().unwrap().geometry.as_ref().unwrap())
    }

    #[test]
    fn a_non_polygon_is_refused_by_name_and_left_alone() {
        let mut seg = builders::board_segment("F.SilkS", 0.1, 0.0, 0.0, 1.0, 0.0);
        let before = seg.clone();

        let err = replace_polygon_outline(&mut seg, "J2", "u-1", &square(), (0, 0), &no_rotation())
            .expect_err("a segment must not take a vertex list");

        let message = format!("{err:#}");
        assert!(
            message.contains("is a segment"),
            "the refusal must name the kind it found, so the caller knows why: {message}"
        );
        assert_eq!(
            seg, before,
            "a refused edit must not mutate the shape — the caller still sends it"
        );
    }

    #[test]
    fn fewer_than_three_points_is_refused_and_leaves_the_outline_intact() {
        let mut poly = builders::board_polygon("F.SilkS", 0.1, true, &[square()]);
        let before = outline_of(&poly);

        let err = replace_polygon_outline(
            &mut poly,
            "J2",
            "u-1",
            &[(0.0, 0.0), (1.0, 0.0)],
            (0, 0),
            &no_rotation(),
        )
        .expect_err("two points cannot be a polygon");

        assert!(format!("{err:#}").contains("at least 3 points"), "{err:#}");
        assert_eq!(
            outline_of(&poly),
            before,
            "the original outline must survive a refused edit"
        );
    }

    #[test]
    fn a_second_outline_is_refused_rather_than_discarded() {
        let mut poly = builders::board_polygon(
            "F.SilkS",
            0.1,
            true,
            &[square(), vec![(5.0, 5.0), (6.0, 5.0), (6.0, 6.0)]],
        );
        let before = poly.clone();

        let err =
            replace_polygon_outline(&mut poly, "J2", "u-1", &square(), (0, 0), &no_rotation())
                .expect_err("two outlines cannot be rebuilt as one");

        let message = format!("{err:#}");
        assert!(message.contains("2 outline(s)"), "{message}");
        assert_eq!(
            poly, before,
            "refusing is the whole point: rebuilding would delete the second outline"
        );
    }

    #[test]
    fn a_hole_is_refused_rather_than_discarded() {
        use kiapi::common::types::graphic_shape::Geometry;
        let mut poly = builders::board_polygon("F.SilkS", 0.1, true, &[square()]);
        // `board_polygon` cannot build a hole, so inject one.
        if let Some(Geometry::Polygon(ps)) = poly.shape.as_mut().and_then(|s| s.geometry.as_mut()) {
            ps.polygons[0].holes.push(kiapi::common::types::PolyLine {
                nodes: vec![],
                closed: true,
            });
        }
        let before = poly.clone();

        let err =
            replace_polygon_outline(&mut poly, "J2", "u-1", &square(), (0, 0), &no_rotation())
                .expect_err("a cutout must not be silently dropped");

        assert!(format!("{err:#}").contains("1 hole(s)"), "{err:#}");
        assert_eq!(poly, before, "the cutout must still be there");
    }

    #[test]
    fn the_rebuilt_outline_is_closed_and_anchored() {
        let mut poly = builders::board_polygon("F.SilkS", 0.1, true, &[vec![(9.0, 9.0)]]);
        let anchor = (builders::mm_to_nm(100.0), builders::mm_to_nm(50.0));

        let kind =
            replace_polygon_outline(&mut poly, "J2", "u-1", &square(), anchor, &no_rotation())
                .expect("a single-outline polygon is editable");
        assert_eq!(kind, "polygon");

        // Footprint-local mm in, absolute board nm out: anchor + local.
        let expected: Vec<(i64, i64)> = square()
            .iter()
            .map(|&(x, y)| {
                (
                    anchor.0 + builders::mm_to_nm(x),
                    anchor.1 + builders::mm_to_nm(y),
                )
            })
            .collect();
        assert_eq!(outline_of(&poly), expected);

        use kiapi::common::types::graphic_shape::Geometry;
        let Some(Geometry::Polygon(ps)) = poly.shape.as_ref().and_then(|s| s.geometry.as_ref())
        else {
            panic!("still a polygon");
        };
        assert_eq!(ps.polygons.len(), 1, "exactly one outline is written");
        assert!(ps.polygons[0].holes.is_empty());
        assert!(
            ps.polygons[0].outline.as_ref().unwrap().closed,
            "an open outline renders as a polyline, not a filled pour"
        );
    }

    #[test]
    fn the_rebuilt_outline_follows_the_footprints_rotation() {
        let mut poly = builders::board_polygon("F.SilkS", 0.1, true, &[vec![(0.0, 0.0)]]);
        let anchor = (builders::mm_to_nm(10.0), builders::mm_to_nm(20.0));
        let rotate = Xform::Rotate {
            cx_nm: 0,
            cy_nm: 0,
            delta_deg: 90.0,
        };

        replace_polygon_outline(&mut poly, "J2", "u-1", &square(), anchor, &rotate)
            .expect("editable");

        // A point 2mm along local +X lands 2mm along board -Y at 90 degrees.
        // Getting this backwards mirrors the artwork, which reads as plausible
        // silkscreen and is exactly what nobody would notice in a diff.
        let got = outline_of(&poly);
        assert_eq!(got[0], anchor, "the first vertex is the anchor itself");
        assert_eq!(
            got[1],
            (anchor.0, anchor.1 - builders::mm_to_nm(2.0)),
            "local +X must rotate to board -Y"
        );
    }

    // ─── replace_shape_points: segments, arcs, circles ─────────────────────

    #[test]
    fn segment_arc_and_circle_points_follow_the_footprints_frame() {
        let anchor = (builders::mm_to_nm(10.0), builders::mm_to_nm(20.0));
        let rotate = Xform::Rotate {
            cx_nm: 0,
            cy_nm: 0,
            delta_deg: 90.0,
        };
        let mm = builders::mm_to_nm;

        let mut seg = builders::board_segment("B.SilkS", 0.12, 0.0, 0.0, 1.0, 0.0);
        let kind = replace_shape_points(
            &mut seg,
            "D6602",
            "u-1",
            &[(0.0, 0.0), (2.0, 0.0)],
            anchor,
            &rotate,
        )
        .expect("a segment takes two points");
        assert_eq!(kind, "segment");
        assert_eq!(
            outline_of(&seg),
            vec![anchor, (anchor.0, anchor.1 - mm(2.0))]
        );

        let mut arc = builders::board_arc("F.SilkS", 0.12, 0.0, -1.0, 1.0, 0.0, 0.0, 1.0);
        replace_shape_points(
            &mut arc,
            "D1",
            "u-2",
            &[(0.0, -1.0), (-1.0, 0.0), (0.0, 1.0)],
            (0, 0),
            &no_rotation(),
        )
        .expect("an arc takes three points");
        assert_eq!(
            outline_of(&arc),
            vec![(0, mm(-1.0)), (mm(-1.0), 0), (0, mm(1.0))]
        );

        let mut circle = builders::board_circle("F.CrtYd", 0.05, 0.0, 0.0, 0.5, false);
        replace_shape_points(
            &mut circle,
            "D1",
            "u-3",
            &[(0.0, 0.0), (0.75, 0.0)],
            (0, 0),
            &no_rotation(),
        )
        .expect("a circle takes centre and radius point");
        assert_eq!(outline_of(&circle), vec![(0, 0), (mm(0.75), 0)]);
    }

    #[test]
    fn wrong_counts_rectangles_and_repeated_points_are_refused_untouched() {
        let mut seg = builders::board_segment("F.SilkS", 0.1, 0.0, 0.0, 1.0, 0.0);
        let before = seg.clone();
        for points in [
            vec![(0.0, 0.0)],
            vec![(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)],
            vec![(1.0, 1.0), (1.0, 1.0)],
        ] {
            assert!(
                replace_shape_points(&mut seg, "J2", "u-1", &points, (0, 0), &no_rotation())
                    .is_err()
            );
            assert_eq!(seg, before);
        }

        let mut rect = builders::board_rectangle("F.Fab", 0.1, 0.0, 0.0, 1.0, 1.0, false);
        let before = rect.clone();
        let error = replace_shape_points(
            &mut rect,
            "J2",
            "u-4",
            &[(0.0, 0.0), (2.0, 2.0)],
            (0, 0),
            &no_rotation(),
        )
        .expect_err("a live rectangle is refused");
        assert!(format!("{error:#}").contains("save and close"));
        assert_eq!(rect, before);
    }
}

#[cfg(test)]
mod pad_readback_tests {
    use super::*;

    /// A live pad reports its corner ratio at pad level, so a paste-only
    /// aperture's ratio is visible, and its pad-stack zone connection; a stack
    /// with no zone settings reports none rather than a guess.
    #[test]
    fn live_pad_reports_corner_ratio_and_zone_connection() {
        use kiapi::board::types::{
            BoardLayer, Pad, PadStack, PadStackLayer, PadStackShape, ZoneConnectionSettings,
            ZoneConnectionStyle,
        };
        let pad = |zone: Option<ZoneConnectionStyle>| Pad {
            pad_stack: Some(PadStack {
                layers: vec![BoardLayer::BlFPaste as i32],
                copper_layers: vec![PadStackLayer {
                    layer: BoardLayer::BlFCu as i32,
                    shape: PadStackShape::PssRoundrect as i32,
                    corner_rounding_ratio: 0.1,
                    ..Default::default()
                }],
                zone_settings: zone.map(|style| ZoneConnectionSettings {
                    zone_connection: style as i32,
                    thermal_spokes: None,
                }),
                ..Default::default()
            }),
            ..Default::default()
        };
        let geometry = pad_geometry(&pad(Some(ZoneConnectionStyle::ZcsFull)));
        assert_eq!(geometry.corner_rounding_ratio, Some(0.1));
        assert_eq!(geometry.zone_connection, Some(IpcPadZoneConnection::Solid));
        assert_eq!(
            pad_geometry(&pad(Some(ZoneConnectionStyle::ZcsInherited))).zone_connection,
            Some(IpcPadZoneConnection::Inherited)
        );
        assert_eq!(pad_geometry(&pad(None)).zone_connection, None);
        assert_eq!(
            pad_geometry(&pad(Some(ZoneConnectionStyle::ZcsUnknown))).zone_connection,
            None
        );
    }

    /// A live pad reports exactly the thermal spokes its stack carries: an
    /// unset width or gap stays absent, an explicit zero stays zero, and a
    /// stack without spokes reports none.
    #[test]
    fn live_pad_reports_thermal_spokes_exactly() {
        use kiapi::board::types::{
            Pad, PadStack, ThermalSpokeSettings, ZoneConnectionSettings, ZoneConnectionStyle,
        };
        let pad = |spokes: Option<ThermalSpokeSettings>| Pad {
            pad_stack: Some(PadStack {
                zone_settings: Some(ZoneConnectionSettings {
                    zone_connection: ZoneConnectionStyle::ZcsInherited as i32,
                    thermal_spokes: spokes,
                }),
                ..Default::default()
            }),
            ..Default::default()
        };
        let reported = pad_geometry(&pad(Some(ThermalSpokeSettings {
            width: Some(kiapi::common::types::Distance { value_nm: 0 }),
            angle: Some(kiapi::common::types::Angle {
                value_degrees: 45.0,
            }),
            gap: None,
        })));
        assert_eq!(
            reported.thermal,
            Some(IpcPadThermal {
                spoke_width: Some(0.0),
                gap: None,
                spoke_angle: Some(45.0),
            })
        );
        assert_eq!(pad_geometry(&pad(None)).thermal, None);
    }
}

#[cfg(test)]
mod pad_thermal_tests {
    use super::*;

    fn pad(thermal: IpcPadThermal) -> IpcPadDefinition {
        IpcPadDefinition {
            number: "1".into(),
            pad_type: "smd".into(),
            shape: "rect".into(),
            x: 0.0,
            y: 0.0,
            rotation: 0.0,
            size_x: 1.0,
            size_y: 1.0,
            drill_x: None,
            drill_y: None,
            drill_oval: false,
            layers: vec!["F.Cu".into()],
            roundrect_ratio: 0.0,
            custom: None,
            zone_connection: None,
            thermal,
            margins: Default::default(),
        }
    }

    fn sent_zone_settings(
        thermal: IpcPadThermal,
    ) -> anyhow::Result<Option<kiapi::board::types::ZoneConnectionSettings>> {
        let item = KiCadIpcClient::build_footprint_item(
            "Lib:Part",
            "U1",
            "part",
            &[pad(thermal)],
            &[],
            &Default::default(),
            0.0,
            0.0,
            0.0,
            "F.Cu",
        )?;
        let footprint = kiapi::board::types::FootprintInstance::decode(item.value.as_slice())?;
        let child = footprint
            .definition
            .unwrap()
            .items
            .into_iter()
            .find(|child| crate::builders::any_is(child, "kiapi.board.types.Pad"))
            .unwrap();
        Ok(kiapi::board::types::Pad::decode(child.value.as_slice())?
            .pad_stack
            .unwrap()
            .zone_settings)
    }

    /// KiCad 10's `PADSTACK::Deserialize` reads the spoke angle whenever
    /// spokes are present, as 0° when it is missing, so the builder refuses a
    /// width or gap without one; invalid values are refused as well. A
    /// definition with no thermal settings sends no zone settings, as before.
    #[test]
    fn thermal_spokes_need_an_angle_and_valid_values() {
        let error = format!(
            "{:#}",
            sent_zone_settings(IpcPadThermal {
                gap: Some(0.2),
                ..Default::default()
            })
            .unwrap_err()
        );
        assert!(error.contains("need an angle"), "{error}");
        for invalid in [
            IpcPadThermal {
                spoke_width: Some(f64::NAN),
                spoke_angle: Some(45.0),
                ..Default::default()
            },
            IpcPadThermal {
                gap: Some(-0.1),
                spoke_angle: Some(45.0),
                ..Default::default()
            },
            IpcPadThermal {
                spoke_angle: Some(f64::INFINITY),
                ..Default::default()
            },
        ] {
            assert!(sent_zone_settings(invalid).is_err(), "{invalid:?}");
        }
        assert_eq!(sent_zone_settings(IpcPadThermal::default()).unwrap(), None);

        let sent = sent_zone_settings(IpcPadThermal {
            spoke_width: Some(0.0),
            gap: None,
            spoke_angle: Some(90.0),
        })
        .unwrap()
        .unwrap();
        assert_eq!(
            sent.zone_connection,
            kiapi::board::types::ZoneConnectionStyle::ZcsInherited as i32
        );
        let spokes = sent.thermal_spokes.unwrap();
        assert_eq!(
            spokes.width,
            Some(kiapi::common::types::Distance { value_nm: 0 })
        );
        assert_eq!(spokes.gap, None);
        assert_eq!(spokes.angle.map(|angle| angle.value_degrees), Some(90.0));
    }

    /// A stack sent without zone settings is what KiCad holds as inherited
    /// with `DefaultThermalSpokeAngleForShape`: 90° for oval and the
    /// rectangles, 45° otherwise, custom pads included. Present settings are
    /// returned untouched.
    #[test]
    fn canonical_zone_settings_follow_kicads_deserialize_defaults() {
        use kiapi::board::types::{PadStack, PadStackLayer, PadStackShape};
        let stack = |shape: PadStackShape| PadStack {
            copper_layers: vec![PadStackLayer {
                shape: shape as i32,
                ..Default::default()
            }],
            ..Default::default()
        };
        for (shape, angle) in [
            (PadStackShape::PssCircle, 45.0),
            (PadStackShape::PssCustom, 45.0),
            (PadStackShape::PssTrapezoid, 45.0),
            (PadStackShape::PssRectangle, 90.0),
            (PadStackShape::PssOval, 90.0),
            (PadStackShape::PssRoundrect, 90.0),
            (PadStackShape::PssChamferedrect, 90.0),
        ] {
            let settings = crate::builders::canonical_pad_zone_settings(&stack(shape));
            assert_eq!(
                settings.zone_connection,
                kiapi::board::types::ZoneConnectionStyle::ZcsInherited as i32
            );
            let spokes = settings.thermal_spokes.unwrap();
            assert_eq!((spokes.width, spokes.gap), (None, None));
            assert_eq!(
                spokes.angle.map(|angle| angle.value_degrees),
                Some(angle),
                "{shape:?}"
            );
        }
        let mut explicit = stack(PadStackShape::PssCustom);
        explicit.zone_settings = Some(kiapi::board::types::ZoneConnectionSettings {
            zone_connection: kiapi::board::types::ZoneConnectionStyle::ZcsFull as i32,
            thermal_spokes: None,
        });
        assert_eq!(
            crate::builders::canonical_pad_zone_settings(&explicit),
            explicit.zone_settings.unwrap()
        );
    }
}

#[cfg(test)]
mod footprint_input_validation_tests {
    use super::*;

    #[test]
    fn non_finite_custom_pad_or_footprint_transforms_are_refused_before_serialization() {
        let pad = IpcPadDefinition {
            number: "1".into(),
            pad_type: "smd".into(),
            shape: "custom".into(),
            x: 0.0,
            y: 0.0,
            rotation: 0.0,
            size_x: 0.16,
            size_y: 0.16,
            drill_x: None,
            drill_y: None,
            drill_oval: false,
            layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
            roundrect_ratio: 0.0,
            zone_connection: None,
            thermal: Default::default(),
            custom: Some(crate::IpcCustomPad {
                anchor: crate::IpcCustomPadAnchor::Circle,
                primitives: vec![crate::IpcPadPrimitive::Rect {
                    start: (-0.1, -0.1),
                    end: (0.1, 0.1),
                    width: 0.0,
                    filled: true,
                }],
            }),
            margins: Default::default(),
        };
        let build = |pad: &IpcPadDefinition, x, y, rotation| {
            KiCadIpcClient::build_footprint_item(
                "Test:Custom",
                "U1",
                "",
                std::slice::from_ref(pad),
                &[],
                &IpcFieldPlacement::default(),
                x,
                y,
                rotation,
                "F.Cu",
            )
        };
        assert!(build(&pad, 1.0, 2.0, 37.0).is_ok());
        for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            for [x, y, rotation] in [
                [invalid, 0.0, 0.0],
                [0.0, invalid, 0.0],
                [0.0, 0.0, invalid],
            ] {
                assert!(build(&pad, x, y, rotation).is_err());
            }
            for field in 0..3 {
                let mut invalid_pad = pad.clone();
                match field {
                    0 => invalid_pad.x = invalid,
                    1 => invalid_pad.y = invalid,
                    _ => invalid_pad.rotation = invalid,
                }
                assert!(build(&invalid_pad, 1.0, 2.0, 37.0).is_err());
            }
        }
    }
}

#[cfg(test)]
mod stackup_tests {
    use super::*;
    use kiapi::board::board_stackup_layer::Details;
    use kiapi::board::types::BoardLayer;
    use kiapi::board::{
        BoardEdgeConnector, BoardEdgeConnectorType, BoardEdgeSettings, BoardFinish,
        BoardImpedanceControl, BoardStackup, BoardStackupDielectricLayer,
        BoardStackupDielectricProperties, BoardStackupDielectricType, BoardStackupLayer,
        BoardStackupLayerType, BoardStackupSilkscreenLayer, BoardStackupSoldermaskLayer,
        EdgePlating,
    };
    use kiapi::common::types::{Color, Distance};

    fn nm(value_nm: i64) -> Option<Distance> {
        Some(Distance { value_nm })
    }

    fn entry(layer: BoardLayer, kind: BoardStackupLayerType, thickness: i64) -> BoardStackupLayer {
        BoardStackupLayer {
            thickness: nm(thickness),
            layer: layer as i32,
            enabled: true,
            r#type: kind as i32,
            ..Default::default()
        }
    }

    fn sample() -> BoardStackup {
        let mut silk = entry(
            BoardLayer::BlFSilkS,
            BoardStackupLayerType::BsltSilkscreen,
            0,
        );
        silk.user_name = "F.Silkscreen".into();
        silk.details = Some(Details::Silkscreen(BoardStackupSilkscreenLayer {
            material_name: "Not specified".into(),
        }));

        let mut mask = entry(
            BoardLayer::BlFMask,
            BoardStackupLayerType::BsltSoldermask,
            10_000,
        );
        mask.color = Some(Color {
            r: 0.0,
            g: 0.5,
            b: 0.0,
            a: 1.0,
        });
        mask.details = Some(Details::Soldermask(BoardStackupSoldermaskLayer {
            epsilon_r: 3.3,
            loss_tangent: 0.0,
            material_name: "Not specified".into(),
            thickness: nm(10_000),
        }));

        let mut copper = entry(BoardLayer::BlFCu, BoardStackupLayerType::BsltCopper, 35_000);
        copper.material_name = "copper".into();

        // KiCad sends BL_UNDEFINED for a dielectric; this slot has two sub-layers.
        let mut core = entry(
            BoardLayer::BlUndefined,
            BoardStackupLayerType::BsltDielectric,
            200_000,
        );
        core.details = Some(Details::Dielectric(BoardStackupDielectricLayer {
            layer: vec![
                BoardStackupDielectricProperties {
                    epsilon_r: 4.5,
                    loss_tangent: 0.02,
                    material_name: "FR4".into(),
                    thickness: nm(200_000),
                    thickness_locked: true,
                    ..Default::default()
                },
                BoardStackupDielectricProperties {
                    epsilon_r: 4.4,
                    loss_tangent: 0.018,
                    material_name: "FR4".into(),
                    thickness: nm(100_000),
                    ..Default::default()
                },
            ],
            r#type: BoardStackupDielectricType::BsdtCore as i32,
        }));

        let mut inner = entry(
            BoardLayer::BlIn1Cu,
            BoardStackupLayerType::BsltCopper,
            15_200,
        );
        inner.enabled = false;

        BoardStackup {
            finish: Some(BoardFinish {
                type_name: "ENIG".into(),
            }),
            impedance: Some(BoardImpedanceControl {
                is_controlled: true,
            }),
            edge: Some(BoardEdgeSettings {
                connector: Some(BoardEdgeConnector {
                    r#type: BoardEdgeConnectorType::BectBeveled as i32,
                }),
                castellation: None,
                plating: Some(EdgePlating {
                    has_edge_plating: true,
                }),
            }),
            layers: vec![silk, mask, copper, core, inner],
        }
    }

    #[test]
    fn every_serialized_field_reaches_the_crate_type() {
        let stackup = stackup_from_proto(&sample());

        assert_eq!(stackup.finish.as_deref(), Some("ENIG"));
        assert_eq!(stackup.impedance_controlled, Some(true));
        assert_eq!(stackup.edge_connector.as_deref(), Some("beveled"));
        assert_eq!(stackup.has_edge_plating, Some(true));

        let [silk, mask, copper, core, inner] = stackup.layers.as_slice() else {
            panic!("five entries, in order: {:?}", stackup.layers);
        };
        assert_eq!(silk.layer.as_deref(), Some("F.SilkS"));
        assert_eq!(silk.kind, "silkscreen");
        assert_eq!(silk.user_name.as_deref(), Some("F.Silkscreen"));
        assert_eq!(silk.material, "Not specified");
        assert_eq!(silk.color, None, "no color unless the board specifies one");

        assert_eq!(mask.layer.as_deref(), Some("F.Mask"));
        assert_eq!(mask.kind, "soldermask");
        assert_eq!(mask.thickness_nm, 10_000);
        assert_eq!(mask.epsilon_r, Some(3.3));
        assert_eq!(mask.loss_tangent, Some(0.0));
        assert_eq!(mask.color.as_deref(), Some("#008000FF"));

        assert_eq!(copper.layer.as_deref(), Some("F.Cu"));
        assert_eq!(copper.material, "copper");
        assert_eq!(copper.thickness_nm, 35_000);
        assert_eq!(copper.epsilon_r, None);

        assert_eq!(core.layer, None, "a dielectric is not a board layer");
        assert_eq!(core.kind, "dielectric");
        assert_eq!(core.dielectric_type.as_deref(), Some("core"));
        assert_eq!(core.dielectric.len(), 2);
        assert_eq!(core.dielectric[1].thickness_nm, 100_000);
        assert_eq!(core.dielectric[1].epsilon_r, 4.4);
        assert!(core.dielectric[0].thickness_locked);

        assert_eq!(inner.layer.as_deref(), Some("In1.Cu"));
        assert_eq!(inner.enabled, Some(false));
        assert_eq!(copper.enabled, Some(true));
    }

    #[test]
    fn a_stackup_with_no_finish_or_edge_settings_reads_as_not_reported() {
        let stackup = stackup_from_proto(&BoardStackup::default());
        assert_eq!(stackup.finish, None);
        assert_eq!(stackup.impedance_controlled, None);
        assert_eq!(stackup.edge_connector, None);
        assert_eq!(stackup.has_edge_plating, None);
        assert!(stackup.layers.is_empty());
    }

    /// The shape KiCad 10.0.4's `BOARD_STACKUP::Serialize` puts on the wire:
    /// each entry's thickness, layer and type only, `enabled` never set, and a
    /// dielectric whose detail is present but empty because its sub-layers
    /// went to a detached `New()` message. None of the missing values may read
    /// as a fact — not zero copper, not "disabled", not "no finish".
    #[test]
    fn kicad_10_0_4s_partial_answer_reports_nothing_it_did_not_send() {
        let bare =
            |layer: BoardLayer, kind: BoardStackupLayerType, thickness: i64| BoardStackupLayer {
                enabled: false,
                ..entry(layer, kind, thickness)
            };
        let mut copper = bare(BoardLayer::BlFCu, BoardStackupLayerType::BsltCopper, 35_000);
        copper.material_name = "copper".into();
        let mut core = bare(
            BoardLayer::BlUndefined,
            BoardStackupLayerType::BsltDielectric,
            1_510_000,
        );
        core.details = Some(Details::Dielectric(BoardStackupDielectricLayer::default()));
        let mask = bare(
            BoardLayer::BlFMask,
            BoardStackupLayerType::BsltSoldermask,
            10_000,
        );
        let stackup = stackup_from_proto(&BoardStackup {
            layers: vec![mask, copper, core],
            ..Default::default()
        });

        assert_eq!(stackup.finish, None);
        assert_eq!(stackup.impedance_controlled, None);
        assert_eq!(stackup.edge_connector, None);
        assert_eq!(stackup.has_edge_plating, None);
        for layer in &stackup.layers {
            assert_eq!(layer.enabled, None, "{layer:?}");
        }
        let core = &stackup.layers[2];
        assert_eq!(core.dielectric_type, None, "BSDT_UNKNOWN is no type");
        assert!(core.dielectric.is_empty());
        assert_eq!(core.thickness_nm, 1_510_000);
        assert_eq!(stackup.layers[0].epsilon_r, None);
    }
}

#[cfg(test)]
mod busy_retry_tests {
    use super::*;
    use std::time::Duration;

    fn status(code: kiapi::common::ApiStatusCode) -> anyhow::Error {
        anyhow::Error::new(ApiStatusError {
            code: code as i32,
            code_name: code.as_str_name().to_string(),
            message: "test".to_string(),
        })
        .context("SaveDocument")
    }

    #[test]
    fn a_request_refused_busy_is_sent_again_until_it_is_handled() {
        let mut calls = 0;
        let out = retry_while_busy(Duration::from_secs(10), || {
            calls += 1;
            if calls < 3 {
                Err(status(kiapi::common::ApiStatusCode::AsBusy))
            } else {
                Ok(calls)
            }
        });
        assert_eq!(out.unwrap(), 3);
    }

    #[test]
    fn any_other_error_and_the_deadline_end_the_wait() {
        let mut calls = 0;
        let out: Result<()> = retry_while_busy(Duration::from_secs(10), || {
            calls += 1;
            Err(status(kiapi::common::ApiStatusCode::AsBadRequest))
        });
        assert!(out.is_err());
        assert_eq!(calls, 1);

        let mut calls = 0;
        let out: Result<()> = retry_while_busy(Duration::ZERO, || {
            calls += 1;
            Err(status(kiapi::common::ApiStatusCode::AsBusy))
        });
        let error = out.unwrap_err();
        assert!(ApiStatusError::from_error(&error).is_some_and(ApiStatusError::is_busy));
        assert_eq!(calls, 1);
    }
}
