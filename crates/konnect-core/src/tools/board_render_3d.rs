//! `render_board_3d` — kicad-cli's 3-D board renderer with every view,
//! quality and light option of `kicad-cli pcb render` (KiCad 10.0.7).
//!
//! `get_board_2d_view` stays the plain top view. This tool adds the camera
//! (side, rotation, perspective, zoom, pan, pivot), the quality presets, floor
//! and background, the lights, and a file output for pictures too large to
//! travel as base64.

use crate::mcp::error::ToolErrorKind;
use crate::mcp::protocol::{CallToolResult, ToolContent};
use crate::tool;
use crate::tools::cli::{self, CliTimedOut, PcbRenderOptions, RenderLight};
use crate::tools::{invalid_arg, opt_positive_f64, opt_u32, require_str, ToolContext, ToolDef};
use serde_json::{json, Value};
use std::future::Future;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// kicad-cli's own default size.
const DEFAULT_WIDTH_PX: u32 = 1600;
const DEFAULT_HEIGHT_PX: u32 = 900;
const MIN_SIDE_PX: u32 = 64;
/// Longest side of a picture returned inline: the limit `get_board_2d_view`
/// has always had. A larger picture is megabytes of base64 in one reply.
pub(crate) const MAX_INLINE_SIDE_PX: u32 = 4000;
/// Longest side of a picture that is only written to a file.
const MAX_FILE_SIDE_PX: u32 = 8192;

/// Ray tracing a large board at a few thousand pixels takes minutes, so the
/// default is well above the ten minutes the other kicad-cli calls get.
const DEFAULT_TIMEOUT_SECONDS: u32 = 1800;
const MIN_TIMEOUT_SECONDS: u32 = 10;
const MAX_TIMEOUT_SECONDS: u32 = 14_400;

/// How often a running render reports progress, which is what keeps a
/// client's idle timer from abandoning the call.
const HEARTBEAT: Duration = Duration::from_secs(10);

pub(crate) fn tool() -> ToolDef {
    tool!(
        "render_board_3d",
        "Render the saved board in 3D with kicad-cli (`pcb render`) from any view: a side or a \
         free rotation, orthographic or perspective, with zoom, pan and pivot, at kicad-cli's \
         basic or high (full ray-tracing effects) quality, with optional floor, background and \
         light settings. Writes a PNG or JPEG to `output` and answers with its path, the pixel \
         size read back from the file and the options passed to kicad-cli; without `output` \
         the picture is rendered in a temporary directory and returned inline. Nothing is \
         written beside the board by Konnect. A high-quality render of a large board at a few \
         thousand pixels takes minutes: raise `timeout_seconds` rather than the client's \
         patience, and write it to `output` instead of returning it inline. Reads the saved \
         file only, not unsaved editor state. For the plain top view use get_board_2d_view; \
         for layer-aware 2-D output use export_svg.",
        json!({
            "type": "object",
            "properties": {
                "board": { "type": "string", "description": "Path to .kicad_pcb file" },
                "output": { "type": "string", "description": "File to write: .png, or .jpg/.jpeg for JPEG (kicad-cli --output). An existing file is replaced only once the render succeeded. Omit to get the picture inline." },
                "inline": { "type": "boolean", "description": "Return the picture as base64 image content. Default: true without `output`, false with it." },
                "width_px": { "type": "integer", "default": DEFAULT_WIDTH_PX, "minimum": MIN_SIDE_PX, "maximum": MAX_FILE_SIDE_PX, "description": "Image width in pixels (--width). At most 4000 when the picture is returned inline, 8192 when it is only written to `output`. kicad-cli can write a few pixels fewer than asked (10.0.7 on Windows: 1200 x 800 gave 1176 x 784); the reply states the size of the file." },
                "height_px": { "type": "integer", "default": DEFAULT_HEIGHT_PX, "minimum": MIN_SIDE_PX, "maximum": MAX_FILE_SIDE_PX, "description": "Image height in pixels (--height). Same limits as width_px." },
                "side": { "type": "string", "enum": cli::PCB_RENDER_SIDES, "description": "Side to look from (--side). kicad-cli's default: top." },
                "quality": { "type": "string", "enum": cli::PCB_RENDER_QUALITIES, "description": "Render quality (--quality). basic: kicad-cli's default, fast. high: the full ray-tracing effects, slow at large sizes. user: the 3D viewer render settings of the user's KiCad configuration. job_settings: as kicad-cli lists it, meant for KiCad jobsets." },
                "background": { "type": "string", "enum": cli::PCB_RENDER_BACKGROUNDS, "description": "Image background (--background). default: transparent for PNG, opaque for JPEG." },
                "preset": { "type": "string", "description": "Appearance preset (--preset): follow_pcb_editor, follow_plot_settings (kicad-cli's default), or the name of a preset saved in KiCad's 3D viewer. kicad-cli 10.0.7 renders without an error when the name is unknown." },
                "use_board_stackup_colors": { "type": "boolean", "default": false, "description": "Use the colors of the board stackup instead of the preset's (--use-board-stackup-colors)" },
                "floor": { "type": "boolean", "default": false, "description": "Floor, shadows and post-processing, even when the quality setting leaves them off (--floor)" },
                "perspective": { "type": "boolean", "default": false, "description": "Perspective projection instead of orthogonal (--perspective)" },
                "zoom": { "type": "number", "exclusiveMinimum": 0, "description": "Camera zoom (--zoom). kicad-cli's default: 1. Below 1 pulls back, which a rotated perspective view can need to keep the whole board in the frame." },
                "pan": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Pan the camera, [x, y, z] (--pan 'X,Y,Z'), e.g. [3, 0, 0]" },
                "pivot_cm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Pivot point relative to the board center in centimeters, [x, y, z] (--pivot 'X,Y,Z'), e.g. [-10, 2, 0]" },
                "rotate_degrees": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Rotate the board, degrees about [x, y, z] (--rotate 'X,Y,Z'), e.g. [-45, 0, 45] for an isometric view. Applied to the view `side` selects." },
                "light_top": { "$ref": "#/$defs/light", "description": "Top light intensity (--light-top)" },
                "light_bottom": { "$ref": "#/$defs/light", "description": "Bottom light intensity (--light-bottom)" },
                "light_side": { "$ref": "#/$defs/light", "description": "Side lights intensity (--light-side)" },
                "light_camera": { "$ref": "#/$defs/light", "description": "Camera light intensity (--light-camera)" },
                "light_side_elevation_degrees": { "type": "integer", "minimum": 0, "maximum": 90, "description": "Side lights elevation angle in whole degrees (--light-side-elevation). kicad-cli's default: 60." },
                "define_vars": { "type": "object", "additionalProperties": { "type": "string" }, "description": "Project text variables to override or add for this render, name to value (--define-var KEY=VALUE, once per entry)" },
                "variant": { "type": "string", "description": "Design variant to render (--variant). Omit for the default variant. One variant per call." },
                "timeout_seconds": { "type": "integer", "default": DEFAULT_TIMEOUT_SECONDS, "minimum": MIN_TIMEOUT_SECONDS, "maximum": MAX_TIMEOUT_SECONDS, "description": "How long kicad-cli may run before it is stopped and the call fails" }
            },
            "required": ["board"],
            "$defs": {
                "light": {
                    "anyOf": [
                        { "type": "number", "minimum": 0, "maximum": 1 },
                        { "type": "array", "items": { "type": "number", "minimum": 0, "maximum": 1 }, "minItems": 3, "maxItems": 3 }
                    ],
                    "description": "One number, or [r, g, b], each in 0-1"
                }
            }
        }),
        |args, ctx| async move { handle_render_board_3d(args, ctx).await }
    )
}

/// One validated `render_board_3d` call.
#[derive(Debug, Clone, PartialEq)]
struct RenderRequest {
    board: PathBuf,
    output: Option<PathBuf>,
    inline: bool,
    width_px: u32,
    height_px: u32,
    options: PcbRenderOptions,
    time_limit: Duration,
}

// ─── Argument reading ─────────────────────────────────────────────────────────
//
// A value that is present and malformed is refused, never read as absent: an
// option silently dropped here would render a different picture than the one
// asked for and report it as success.

fn opt_bool(args: &Value, key: &str) -> Result<Option<bool>, CallToolResult> {
    match &args[key] {
        Value::Null => Ok(None),
        Value::Bool(value) => Ok(Some(*value)),
        _ => Err(invalid_arg(key, "must be true or false")),
    }
}

fn opt_text<'a>(args: &'a Value, key: &str) -> Result<Option<&'a str>, CallToolResult> {
    match &args[key] {
        Value::Null => Ok(None),
        Value::String(text) if text.trim().is_empty() => Err(invalid_arg(key, "must not be empty")),
        // kicad-cli would read it as another option, not as this one's value.
        Value::String(text) if text.starts_with('-') => {
            Err(invalid_arg(key, "must not start with '-'"))
        }
        Value::String(text) => Ok(Some(text)),
        _ => Err(invalid_arg(key, "must be a string")),
    }
}

fn opt_choice(args: &Value, key: &str, choices: &[&str]) -> Result<Option<String>, CallToolResult> {
    match opt_text(args, key)? {
        None => Ok(None),
        Some(choice) if choices.contains(&choice) => Ok(Some(choice.to_string())),
        Some(choice) => Err(invalid_arg(
            key,
            &format!("must be one of {}, got '{choice}'", choices.join(", ")),
        )),
    }
}

fn finite_triple(value: &Value) -> Option<[f64; 3]> {
    let values = value.as_array()?;
    let [x, y, z] = values.as_slice() else {
        return None;
    };
    let triple = [x.as_f64()?, y.as_f64()?, z.as_f64()?];
    triple
        .iter()
        .all(|number| number.is_finite())
        .then_some(triple)
}

fn opt_vector3(args: &Value, key: &str) -> Result<Option<[f64; 3]>, CallToolResult> {
    match &args[key] {
        Value::Null => Ok(None),
        value => finite_triple(value)
            .map(Some)
            .ok_or_else(|| invalid_arg(key, "must be an array of three numbers, [x, y, z]")),
    }
}

fn opt_light(args: &Value, key: &str) -> Result<Option<RenderLight>, CallToolResult> {
    let in_range = |level: &f64| (0.0..=1.0).contains(level);
    let light = match &args[key] {
        Value::Null => return Ok(None),
        Value::Number(level) => level.as_f64().filter(in_range).map(RenderLight::Level),
        value => finite_triple(value)
            .filter(|rgb| rgb.iter().all(in_range))
            .map(RenderLight::Rgb),
    };
    light.map(Some).ok_or_else(|| {
        invalid_arg(
            key,
            "must be one number or an array of three, [r, g, b], each from 0 to 1",
        )
    })
}

fn opt_define_vars(args: &Value, key: &str) -> Result<Vec<(String, String)>, CallToolResult> {
    let entries = match &args[key] {
        Value::Null => return Ok(Vec::new()),
        Value::Object(entries) => entries,
        _ => return Err(invalid_arg(key, "must be an object of name to text value")),
    };
    entries
        .iter()
        .map(|(name, text)| {
            let field = format!("{key}.{name}");
            if name.trim().is_empty() || name.contains('=') || name.starts_with('-') {
                return Err(invalid_arg(
                    &field,
                    "a variable name must not be empty, contain '=' or start with '-'",
                ));
            }
            let text = text
                .as_str()
                .ok_or_else(|| invalid_arg(&field, "must be a string"))?;
            Ok((name.clone(), text.to_string()))
        })
        .collect()
}

fn opt_side_px(args: &Value, key: &str, default: u32, inline: bool) -> Result<u32, CallToolResult> {
    let Some(pixels) = opt_u32(args, key)? else {
        return Ok(default);
    };
    if pixels < MIN_SIDE_PX {
        return Err(invalid_arg(
            key,
            &format!("must be at least {MIN_SIDE_PX}, got {pixels}"),
        ));
    }
    if inline && pixels > MAX_INLINE_SIDE_PX {
        return Err(invalid_arg(
            key,
            &format!(
                "{pixels} is over the {MAX_INLINE_SIDE_PX} px limit for a picture returned \
                 inline; pass `output` and leave `inline` off for up to {MAX_FILE_SIDE_PX} px"
            ),
        ));
    }
    if pixels > MAX_FILE_SIDE_PX {
        return Err(invalid_arg(
            key,
            &format!("must be at most {MAX_FILE_SIDE_PX}, got {pixels}"),
        ));
    }
    Ok(pixels)
}

/// The picture formats kicad-cli writes, by `output` extension.
fn output_mime_type(output: &Path) -> Option<&'static str> {
    let extension = output.extension()?.to_str()?.to_ascii_lowercase();
    match extension.as_str() {
        "png" => Some("image/png"),
        "jpg" | "jpeg" => Some("image/jpeg"),
        _ => None,
    }
}

fn parse_render_request(args: &Value) -> Result<RenderRequest, CallToolResult> {
    let board = PathBuf::from(require_str(args, "board")?);
    let output = match &args["output"] {
        Value::Null => None,
        Value::String(path) if !path.trim().is_empty() => Some(PathBuf::from(path)),
        _ => return Err(invalid_arg("output", "must be a file path")),
    };
    if let Some(output) = &output {
        if output_mime_type(output).is_none() {
            return Err(invalid_arg(
                "output",
                "must end in .png, .jpg or .jpeg: kicad-cli picks the format from the extension",
            ));
        }
    }
    let inline = opt_bool(args, "inline")?.unwrap_or(output.is_none());
    if !inline && output.is_none() {
        return Err(invalid_arg(
            "inline",
            "false needs `output`: otherwise the picture has nowhere to go",
        ));
    }

    let light_side_elevation_degrees = match opt_u32(args, "light_side_elevation_degrees")? {
        Some(degrees) if degrees > 90 => {
            return Err(invalid_arg(
                "light_side_elevation_degrees",
                &format!("must be from 0 to 90, got {degrees}"),
            ))
        }
        degrees => degrees,
    };
    let timeout_seconds = opt_u32(args, "timeout_seconds")?.unwrap_or(DEFAULT_TIMEOUT_SECONDS);
    if !(MIN_TIMEOUT_SECONDS..=MAX_TIMEOUT_SECONDS).contains(&timeout_seconds) {
        return Err(invalid_arg(
            "timeout_seconds",
            &format!(
                "must be from {MIN_TIMEOUT_SECONDS} to {MAX_TIMEOUT_SECONDS}, got {timeout_seconds}"
            ),
        ));
    }

    Ok(RenderRequest {
        board,
        width_px: opt_side_px(args, "width_px", DEFAULT_WIDTH_PX, inline)?,
        height_px: opt_side_px(args, "height_px", DEFAULT_HEIGHT_PX, inline)?,
        output,
        inline,
        options: PcbRenderOptions {
            side: opt_choice(args, "side", cli::PCB_RENDER_SIDES)?,
            background: opt_choice(args, "background", cli::PCB_RENDER_BACKGROUNDS)?,
            quality: opt_choice(args, "quality", cli::PCB_RENDER_QUALITIES)?,
            preset: opt_text(args, "preset")?.map(str::to_string),
            use_board_stackup_colors: opt_bool(args, "use_board_stackup_colors")?.unwrap_or(false),
            floor: opt_bool(args, "floor")?.unwrap_or(false),
            perspective: opt_bool(args, "perspective")?.unwrap_or(false),
            zoom: opt_positive_f64(args, "zoom")?,
            pan: opt_vector3(args, "pan")?,
            pivot_cm: opt_vector3(args, "pivot_cm")?,
            rotate_degrees: opt_vector3(args, "rotate_degrees")?,
            light_top: opt_light(args, "light_top")?,
            light_bottom: opt_light(args, "light_bottom")?,
            light_side: opt_light(args, "light_side")?,
            light_camera: opt_light(args, "light_camera")?,
            light_side_elevation_degrees,
            define_vars: opt_define_vars(args, "define_vars")?,
            variant: opt_text(args, "variant")?.map(str::to_string),
        },
        time_limit: Duration::from_secs(u64::from(timeout_seconds)),
    })
}

// ─── Reading the picture back ─────────────────────────────────────────────────

/// The format and pixel size a PNG or JPEG states about itself, so the reply
/// reports the file kicad-cli wrote rather than the size that was asked for.
pub(crate) fn image_pixel_size(bytes: &[u8]) -> Option<(&'static str, u32, u32)> {
    let be_u32 = |at: usize| {
        bytes
            .get(at..at + 4)
            .map(|b| u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
    };
    let be_u16 = |at: usize| {
        bytes
            .get(at..at + 2)
            .map(|b| u32::from(u16::from_be_bytes([b[0], b[1]])))
    };

    if bytes.starts_with(b"\x89PNG\r\n\x1a\n") && bytes.get(12..16) == Some(b"IHDR".as_slice()) {
        return Some(("png", be_u32(16)?, be_u32(20)?));
    }
    if !bytes.starts_with(&[0xFF, 0xD8]) {
        return None;
    }
    // JPEG: walk the segments to the frame header, which carries the size.
    let mut at = 2;
    loop {
        if *bytes.get(at)? != 0xFF {
            return None;
        }
        let marker = *bytes.get(at + 1)?;
        match marker {
            // Fill byte before a marker.
            0xFF => at += 1,
            // Markers that stand alone, without a length.
            0x01 | 0xD0..=0xD8 => at += 2,
            // Start of frame (every kind but the three C-markers that are tables).
            0xC0..=0xCF if !matches!(marker, 0xC4 | 0xC8 | 0xCC) => {
                return Some(("jpeg", be_u16(at + 7)?, be_u16(at + 5)?));
            }
            // End of image, or start of scan with no frame header before it.
            0xD9 | 0xDA => return None,
            _ => at += 2 + usize::try_from(be_u16(at + 2)?).ok()?,
        }
    }
}

// ─── Handler ──────────────────────────────────────────────────────────────────

/// Run `render`, reporting progress every [`HEARTBEAT`] while it runs.
async fn with_heartbeat<F>(render: F) -> anyhow::Result<()>
where
    F: Future<Output = anyhow::Result<()>>,
{
    tokio::pin!(render);
    let started = Instant::now();
    let mut beats = tokio::time::interval(HEARTBEAT);
    // The first tick of an interval completes at once.
    beats.tick().await;
    let mut beat_count = 0.0;
    loop {
        tokio::select! {
            result = &mut render => return result,
            _ = beats.tick() => {
                beat_count += 1.0;
                crate::mcp::progress::report(
                    beat_count,
                    None,
                    &format!(
                        "kicad-cli pcb render running for {} s",
                        started.elapsed().as_secs()
                    ),
                )
                .await;
            }
        }
    }
}

fn render_failure(error: &anyhow::Error, request: &RenderRequest) -> CallToolResult {
    let reason = match CliTimedOut::limit_in(error) {
        Some(limit) => format!(
            "kicad-cli pcb render did not finish within {} s and was stopped ({} x {} px, \
             quality {}). Raise timeout_seconds (up to {MAX_TIMEOUT_SECONDS}), or lower \
             width_px/height_px or the quality.",
            limit.as_secs_f64(),
            request.width_px,
            request.height_px,
            request.options.quality.as_deref().unwrap_or("basic"),
        ),
        // The whole chain: kicad-cli's own output is its outermost message,
        // and a spawn failure's cause is underneath its context.
        None => format!("{error:#}"),
    };
    CallToolResult::error_kind(
        ToolErrorKind::HandlerError {
            reason: reason.clone(),
        },
        format!("render_board_3d failed: {reason}"),
    )
}

async fn handle_render_board_3d(args: &Value, ctx: &ToolContext) -> anyhow::Result<CallToolResult> {
    let request = match parse_render_request(args) {
        Ok(request) => request,
        Err(refusal) => return Ok(refusal),
    };
    render_board_3d(&request, &ctx.config.kicad_cli).await
}

async fn render_board_3d(
    request: &RenderRequest,
    kicad_cli: &str,
) -> anyhow::Result<CallToolResult> {
    if !tokio::fs::metadata(&request.board)
        .await
        .is_ok_and(|metadata| metadata.is_file())
    {
        let path = request.board.display().to_string();
        return Ok(CallToolResult::error_kind(
            ToolErrorKind::FileNotFound { path: path.clone() },
            format!("Board '{path}' does not exist or is not a file"),
        ));
    }

    // kicad-cli writes project-local settings beside a board that has none.
    // Konnect cannot stop it, so the reply says when it happened.
    let local_settings = request.board.with_extension("kicad_prl");
    let had_local_settings = local_settings.exists();

    let started = Instant::now();
    // Without `output` the picture lives in a temporary directory that is
    // removed when this call ends — never beside the board.
    let temporary;
    let (picture, rendered) = match &request.output {
        Some(output) => (
            output.clone(),
            with_heartbeat(cli::render_pcb_to_file(
                kicad_cli,
                &request.board,
                output,
                request.width_px,
                request.height_px,
                &request.options,
                request.time_limit,
            ))
            .await,
        ),
        None => {
            temporary = tempfile::Builder::new()
                .prefix("konnect-render-")
                .tempdir()?;
            let picture = temporary.path().join("render.png");
            let rendered = with_heartbeat(cli::render_pcb(
                kicad_cli,
                &request.board,
                &picture,
                request.width_px,
                request.height_px,
                &request.options,
                request.time_limit,
            ))
            .await;
            (picture, rendered)
        }
    };
    if let Err(error) = rendered {
        return Ok(render_failure(&error, request));
    }
    let elapsed = started.elapsed();

    let bytes = tokio::fs::read(&picture).await?;
    let Some((format, width_px, height_px)) = image_pixel_size(&bytes) else {
        let reason = format!(
            "kicad-cli reported success, but what it wrote{} is not a PNG or JPEG whose size \
             can be read",
            request
                .output
                .as_ref()
                .map(|output| format!(" to {}", output.display()))
                .unwrap_or_default()
        );
        return Ok(CallToolResult::error_kind(
            ToolErrorKind::HandlerError {
                reason: reason.clone(),
            },
            format!("render_board_3d failed: {reason}"),
        ));
    };

    let mut report = json!({
        "success": true,
        "board": request.board.to_string_lossy(),
        "output": request.output.as_ref().map(|output| output.to_string_lossy()),
        "format": format,
        "width_px": width_px,
        "height_px": height_px,
        "bytes": bytes.len(),
        "inline": request.inline,
        "elapsed_ms": u64::try_from(elapsed.as_millis()).unwrap_or(u64::MAX),
        "timeout_seconds": request.time_limit.as_secs(),
        "kicad_cli_options": cli::pcb_render_view_args(
            request.width_px,
            request.height_px,
            &request.options,
        ),
    });
    if !had_local_settings && local_settings.exists() {
        report["kicad_cli_created"] = json!([local_settings.to_string_lossy()]);
    }

    let mut result = CallToolResult::json(&report);
    if request.inline {
        use base64::Engine;
        result.content.push(ToolContent::Image {
            data: base64::engine::general_purpose::STANDARD.encode(&bytes),
            mime_type: format!("image/{format}"),
        });
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tools::cli::test_support;

    fn parsed(args: Value) -> RenderRequest {
        parse_render_request(&args).unwrap_or_else(|refusal| panic!("refused: {refusal:?}"))
    }

    /// The field a refusal names.
    fn refused_field(args: Value) -> String {
        let refusal = parse_render_request(&args).expect_err("must be refused");
        assert!(refusal.is_error);
        let ToolContent::Text { text } = &refusal.content[0] else {
            panic!("expected text");
        };
        let body: Value = serde_json::from_str(text).unwrap();
        assert_eq!(body["error"]["kind"], "invalid_argument", "{text}");
        body["error"]["field"].as_str().unwrap().to_string()
    }

    fn report_of(result: &CallToolResult) -> Value {
        let ToolContent::Text { text } = &result.content[0] else {
            panic!("expected the report first");
        };
        serde_json::from_str(text).unwrap()
    }

    fn files_in(dir: &Path) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(dir)
            .unwrap()
            .map(|entry| entry.unwrap().file_name().to_string_lossy().to_string())
            .collect();
        names.sort();
        names
    }

    /// A project directory holding one board, and a separate directory with a
    /// fake kicad-cli, so "nothing beside the board" can be checked exactly.
    struct Fixture {
        _root: tempfile::TempDir,
        project: PathBuf,
        board: PathBuf,
        tools: PathBuf,
    }

    fn fixture() -> Fixture {
        let root = tempfile::tempdir().unwrap();
        let project = root.path().join("project");
        let tools = root.path().join("tools");
        std::fs::create_dir_all(&project).unwrap();
        std::fs::create_dir_all(&tools).unwrap();
        let board = project.join("board.kicad_pcb");
        std::fs::write(&board, "(kicad_pcb)").unwrap();
        Fixture {
            _root: root,
            project,
            board,
            tools,
        }
    }

    #[test]
    fn a_bare_call_is_kicad_clis_default_view_returned_inline() {
        let request = parsed(json!({ "board": "b.kicad_pcb" }));
        assert_eq!(request.options, PcbRenderOptions::default());
        assert_eq!((request.width_px, request.height_px), (1600, 900));
        assert_eq!(request.output, None);
        assert!(request.inline);
        assert_eq!(request.time_limit, Duration::from_secs(1800));
        assert_eq!(
            cli::pcb_render_view_args(request.width_px, request.height_px, &request.options),
            ["--width", "1600", "--height", "900"]
        );
    }

    #[test]
    fn every_option_reaches_the_kicad_cli_options() {
        let request = parsed(json!({
            "board": "b.kicad_pcb",
            "output": "out/iso.png",
            "width_px": 6000,
            "height_px": 4000,
            "side": "bottom",
            "quality": "high",
            "background": "opaque",
            "preset": "follow_pcb_editor",
            "use_board_stackup_colors": true,
            "floor": true,
            "perspective": true,
            "zoom": 0.8,
            "pan": [1, 0, -2.5],
            "pivot_cm": [-10, 2, 0],
            "rotate_degrees": [-45, 0, 45],
            "light_top": 0.5,
            "light_bottom": [0.1, 0.2, 0.3],
            "light_side": 1,
            "light_camera": [0, 0, 0],
            "light_side_elevation_degrees": 30,
            "define_vars": { "REV": "B2", "DATE": "2026-12-02" },
            "variant": "Assembly A",
            "timeout_seconds": 3600
        }));
        assert!(!request.inline, "a named file is not also returned inline");
        assert_eq!(request.time_limit, Duration::from_secs(3600));
        assert_eq!(
            cli::pcb_render_view_args(request.width_px, request.height_px, &request.options),
            [
                "--width",
                "6000",
                "--height",
                "4000",
                "--side",
                "bottom",
                "--background",
                "opaque",
                "--quality",
                "high",
                "--preset",
                "follow_pcb_editor",
                "--zoom",
                "0.8",
                "--pan",
                "1,0,-2.5",
                "--pivot",
                "-10,2,0",
                "--rotate",
                "-45,0,45",
                "--light-top",
                "0.5",
                "--light-bottom",
                "0.1,0.2,0.3",
                "--light-side",
                "1",
                "--light-camera",
                "0,0,0",
                "--light-side-elevation",
                "30",
                "--variant",
                "Assembly A",
                "--define-var",
                "DATE=2026-12-02",
                "--define-var",
                "REV=B2",
                "--use-board-stackup-colors",
                "--floor",
                "--perspective"
            ]
        );
    }

    #[test]
    fn a_malformed_option_is_refused_by_name_never_dropped() {
        let board = "b.kicad_pcb";
        let cases = [
            (json!({ "board": board, "side": "diagonal" }), "side"),
            (json!({ "board": board, "quality": "ultra" }), "quality"),
            (json!({ "board": board, "background": 1 }), "background"),
            (json!({ "board": board, "preset": "" }), "preset"),
            (json!({ "board": board, "preset": "--floor" }), "preset"),
            (json!({ "board": board, "variant": "-x" }), "variant"),
            (json!({ "board": board, "floor": "yes" }), "floor"),
            (json!({ "board": board, "perspective": 1 }), "perspective"),
            (
                json!({ "board": board, "use_board_stackup_colors": "true" }),
                "use_board_stackup_colors",
            ),
            (json!({ "board": board, "zoom": 0 }), "zoom"),
            (json!({ "board": board, "zoom": "2" }), "zoom"),
            (json!({ "board": board, "pan": [1, 2] }), "pan"),
            (json!({ "board": board, "pivot_cm": "1,2,3" }), "pivot_cm"),
            (
                json!({ "board": board, "rotate_degrees": [0, "45", 0] }),
                "rotate_degrees",
            ),
            (json!({ "board": board, "light_top": 1.5 }), "light_top"),
            (
                json!({ "board": board, "light_bottom": [0.1, 0.2] }),
                "light_bottom",
            ),
            (
                json!({ "board": board, "light_side": [0.1, 0.2, -0.3] }),
                "light_side",
            ),
            (
                json!({ "board": board, "light_camera": "bright" }),
                "light_camera",
            ),
            (
                json!({ "board": board, "light_side_elevation_degrees": 45.5 }),
                "light_side_elevation_degrees",
            ),
            (
                json!({ "board": board, "light_side_elevation_degrees": 91 }),
                "light_side_elevation_degrees",
            ),
            (
                json!({ "board": board, "define_vars": { "REV": 2 } }),
                "define_vars.REV",
            ),
            (
                json!({ "board": board, "define_vars": { "A=B": "x" } }),
                "define_vars.A=B",
            ),
            (
                json!({ "board": board, "define_vars": ["REV=B"] }),
                "define_vars",
            ),
            (
                json!({ "board": board, "timeout_seconds": 5 }),
                "timeout_seconds",
            ),
            (
                json!({ "board": board, "timeout_seconds": 99999 }),
                "timeout_seconds",
            ),
            (json!({ "board": board, "output": "render.bmp" }), "output"),
            (json!({ "board": board, "output": 7 }), "output"),
            (json!({ "board": board, "inline": false }), "inline"),
            (
                json!({ "board": board, "inline": "no", "output": "a.png" }),
                "inline",
            ),
            (json!({ "board": board, "width_px": 32 }), "width_px"),
            (json!({ "board": board, "height_px": 12.5 }), "height_px"),
            (json!({ "output": "a.png" }), "board"),
        ];
        for (args, field) in cases {
            assert_eq!(refused_field(args.clone()), field, "{args}");
        }
    }

    #[test]
    fn the_inline_limit_is_4000_px_and_a_file_may_be_larger() {
        let board = "b.kicad_pcb";
        // Inline: by default, and when asked for beside a file.
        assert_eq!(
            refused_field(json!({ "board": board, "width_px": 4001 })),
            "width_px"
        );
        assert_eq!(
            refused_field(json!({
                "board": board, "output": "a.png", "inline": true, "height_px": 6000
            })),
            "height_px"
        );
        assert_eq!(
            parsed(json!({ "board": board, "width_px": 4000 })).width_px,
            4000
        );

        let file_only = parsed(json!({
            "board": board, "output": "a.png", "width_px": 8192, "height_px": 6000
        }));
        assert_eq!((file_only.width_px, file_only.height_px), (8192, 6000));
        assert_eq!(
            refused_field(json!({ "board": board, "output": "a.png", "width_px": 8193 })),
            "width_px"
        );
    }

    #[test]
    fn jpeg_is_chosen_by_the_output_extension() {
        assert_eq!(output_mime_type(Path::new("a/b.PNG")), Some("image/png"));
        assert_eq!(output_mime_type(Path::new("b.jpg")), Some("image/jpeg"));
        assert_eq!(output_mime_type(Path::new("b.JPEG")), Some("image/jpeg"));
        assert_eq!(output_mime_type(Path::new("b.webp")), None);
        assert_eq!(output_mime_type(Path::new("render")), None);
    }

    #[test]
    fn pixel_size_is_read_from_png_and_jpeg_headers() {
        assert_eq!(
            image_pixel_size(&test_support::png_header(1200, 800)),
            Some(("png", 1200, 800))
        );

        // SOI, an APP0 segment to step over, then a baseline frame header
        // for 800 rows of 1200 samples.
        let mut jpeg = vec![0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x04, 0x4A, 0x46];
        jpeg.extend([0xFF, 0xC0, 0x00, 0x11, 0x08, 0x03, 0x20, 0x04, 0xB0, 0x03]);
        assert_eq!(image_pixel_size(&jpeg), Some(("jpeg", 1200, 800)));

        assert_eq!(image_pixel_size(b"PNG-test"), None);
        assert_eq!(
            image_pixel_size(&jpeg[..12]),
            None,
            "truncated before the size"
        );
        assert_eq!(image_pixel_size(&[]), None);
    }

    #[tokio::test]
    async fn a_named_output_gets_the_file_and_a_report_without_the_image() {
        let fixture = fixture();
        let cli = test_support::output_writing_cli(&fixture.tools);
        let output = fixture.tools.join("renders").join("iso.png");
        let request = parsed(json!({
            "board": fixture.board,
            "output": output,
            "width_px": 6000,
            "height_px": 4000,
            "quality": "high",
            "perspective": true,
            "rotate_degrees": [-45, 0, 45]
        }));

        let result = render_board_3d(&request, cli.to_str().unwrap())
            .await
            .unwrap();

        assert!(!result.is_error, "{result:?}");
        assert_eq!(result.content.len(), 1, "no inline image was asked for");
        let report = report_of(&result);
        assert_eq!(report["output"], json!(output.to_string_lossy()));
        // The fake kicad-cli wrote a 1200 x 800 picture whatever was asked:
        // the reply states the file, not the request.
        assert_eq!(report["width_px"], 1200);
        assert_eq!(report["height_px"], 800);
        assert_eq!(report["format"], "png");
        assert_eq!(report["inline"], false);
        assert_eq!(
            report["kicad_cli_options"],
            json!([
                "--width",
                "6000",
                "--height",
                "4000",
                "--quality",
                "high",
                "--rotate",
                "-45,0,45",
                "--perspective"
            ])
        );
        assert!(report.get("kicad_cli_created").is_none());
        assert!(std::fs::read(&output).unwrap().starts_with(b"\x89PNG"));

        let sent = test_support::recorded_args(&fixture.tools);
        assert!(sent.starts_with("pcb render --output "), "{sent}");
        assert!(
            sent.contains(
                " --width 6000 --height 4000 --quality high --rotate -45,0,45 --perspective "
            ),
            "{sent}"
        );
        assert_eq!(files_in(&fixture.project), ["board.kicad_pcb"]);
        assert_eq!(files_in(output.parent().unwrap()), ["iso.png"]);
    }

    #[tokio::test]
    async fn without_an_output_the_picture_comes_inline_from_a_temporary_directory() {
        let fixture = fixture();
        let cli = test_support::output_writing_cli(&fixture.tools);
        let request = parsed(json!({ "board": fixture.board, "side": "bottom" }));

        let result = render_board_3d(&request, cli.to_str().unwrap())
            .await
            .unwrap();

        assert!(!result.is_error, "{result:?}");
        let report = report_of(&result);
        assert_eq!(report["output"], Value::Null);
        assert_eq!(report["inline"], true);
        let ToolContent::Image { data, mime_type } = &result.content[1] else {
            panic!("expected the image second");
        };
        assert_eq!(mime_type, "image/png");
        use base64::Engine;
        assert_eq!(
            base64::engine::general_purpose::STANDARD
                .decode(data)
                .unwrap(),
            test_support::png_header(1200, 800)
        );

        // kicad-cli was pointed at a temporary directory, which is gone.
        let sent = test_support::recorded_args(&fixture.tools);
        let staged = sent
            .strip_prefix("pcb render --output ")
            .and_then(|rest| rest.split(" --width ").next())
            .expect("an output path");
        assert!(staged.contains("konnect-render-"), "{sent}");
        assert!(!Path::new(staged).exists(), "{staged} was left behind");
        assert!(
            !Path::new(staged).starts_with(&fixture.project),
            "{staged} is beside the board"
        );
        assert_eq!(files_in(&fixture.project), ["board.kicad_pcb"]);
    }

    #[tokio::test]
    async fn a_render_over_its_time_limit_is_a_clear_error_and_writes_no_file() {
        let fixture = fixture();
        let cli = test_support::slow_cli(&fixture.tools);
        let output = fixture.tools.join("slow.png");
        let mut request = parsed(json!({
            "board": fixture.board, "output": output, "quality": "high"
        }));
        request.time_limit = Duration::from_millis(300);

        let result = render_board_3d(&request, cli.to_str().unwrap())
            .await
            .unwrap();

        assert!(result.is_error);
        let ToolContent::Text { text } = &result.content[0] else {
            panic!("expected text");
        };
        assert!(text.contains("did not finish within 0.3 s"), "{text}");
        assert!(text.contains("timeout_seconds"), "{text}");
        assert!(text.contains("quality high"), "{text}");
        assert!(!output.exists());
        assert_eq!(files_in(&fixture.project), ["board.kicad_pcb"]);
    }

    #[tokio::test]
    async fn a_kicad_cli_error_comes_back_with_kicad_clis_message() {
        let fixture = fixture();
        let cli = test_support::failing_cli(&fixture.tools, "Invalid rotation format");
        let request = parsed(json!({ "board": fixture.board }));

        let result = render_board_3d(&request, cli.to_str().unwrap())
            .await
            .unwrap();

        assert!(result.is_error);
        let ToolContent::Text { text } = &result.content[0] else {
            panic!("expected text");
        };
        assert!(text.contains("kicad-cli exited with 1"), "{text}");
        assert!(text.contains("Invalid rotation format"), "{text}");
    }

    #[tokio::test]
    async fn a_missing_board_is_file_not_found_before_kicad_cli_runs() {
        let fixture = fixture();
        let request = parsed(json!({ "board": fixture.project.join("absent.kicad_pcb") }));

        // An empty kicad-cli cannot be spawned, so reaching it would be a
        // different error.
        let result = render_board_3d(&request, "").await.unwrap();

        assert_eq!(
            crate::mcp::error::extract_error_kind(&result).as_deref(),
            Some("file_not_found")
        );
    }

    #[tokio::test]
    async fn a_kicad_cli_that_cannot_start_is_an_error_result_not_a_panic() {
        let fixture = fixture();
        let request = parsed(json!({ "board": fixture.board }));

        let result = render_board_3d(&request, "").await.unwrap();

        assert!(result.is_error);
        let ToolContent::Text { text } = &result.content[0] else {
            panic!("expected text");
        };
        assert!(text.contains("Failed to spawn kicad-cli"), "{text}");
    }

    #[test]
    fn the_schema_offers_exactly_what_kicad_cli_help_lists() {
        let tool = tool();
        let properties = &tool.input_schema["properties"];
        assert_eq!(properties["side"]["enum"], json!(cli::PCB_RENDER_SIDES));
        assert_eq!(
            properties["quality"]["enum"],
            json!(cli::PCB_RENDER_QUALITIES)
        );
        assert_eq!(
            properties["background"]["enum"],
            json!(cli::PCB_RENDER_BACKGROUNDS)
        );
        assert_eq!(tool.input_schema["required"], json!(["board"]));
        // Every flag of `kicad-cli pcb render --help` but --help itself is
        // named by the option that carries it.
        let described = serde_json::to_string(properties).unwrap();
        for flag in [
            "--output",
            "--define-var",
            "--variant",
            "--width",
            "--height",
            "--side",
            "--background",
            "--quality",
            "--preset",
            "--use-board-stackup-colors",
            "--floor",
            "--perspective",
            "--zoom",
            "--pan",
            "--pivot",
            "--rotate",
            "--light-top",
            "--light-bottom",
            "--light-side",
            "--light-camera",
            "--light-side-elevation",
        ] {
            assert!(described.contains(flag), "no option documents {flag}");
        }
    }

    #[test]
    fn the_schema_accepts_what_the_parser_accepts() {
        let tool = tool();
        let accepted = json!({
            "board": "b.kicad_pcb",
            "output": "a.jpg",
            "inline": true,
            "width_px": 4000,
            "side": "left",
            "light_top": 0.25,
            "light_side": [1, 0.5, 0],
            "light_side_elevation_degrees": 45,
            "rotate_degrees": [-45, 0, 45],
            "define_vars": { "REV": "B2" }
        });
        assert!(tool.input_validator.is_valid(&accepted));
        parsed(accepted);

        for refused in [
            json!({ "board": "b.kicad_pcb", "side": "diagonal" }),
            json!({ "board": "b.kicad_pcb", "light_top": 2 }),
            json!({ "board": "b.kicad_pcb", "rotate_degrees": [1, 2] }),
            json!({ "board": "b.kicad_pcb", "layers": ["F.Cu"] }),
        ] {
            assert!(!tool.input_validator.is_valid(&refused), "{refused}");
        }
    }
}
