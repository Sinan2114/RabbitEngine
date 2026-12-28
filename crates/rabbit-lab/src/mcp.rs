use crate::lab::{self, Params};
use rabbit_body::ArmRig;
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::io::{BufRead, Write};

const PROTOCOL: &str = "2025-11-25";
struct Session {
    p: Params,
    rig: ArmRig,
    last: Value,
    initialized: bool,
    ready: bool,
    full: Option<crate::full::FullSession>,
    local_asset: Option<crate::local_asset_full::LocalSession>,
    band: Option<Box<crate::band_protocol::Session>>,
    probe: Option<Box<crate::probe_protocol::Session>>,
    anatomy: Option<crate::anatomy::AnatomySession>,
}
impl Default for Session {
    fn default() -> Self {
        Self {
            p: Params::default(),
            rig: ArmRig::default(),
            last: Value::Null,
            initialized: false,
            ready: false,
            full: None,
            local_asset: None,
            band: None,
            probe: None,
            anatomy: None,
        }
    }
}
pub(crate) fn bounded_int(v: Option<&Value>, default: u64, max: u64) -> RenderResult<u32> {
    match v {
        None => Ok(default as u32),
        Some(x) => x
            .as_u64()
            .filter(|n| (1..=max).contains(n))
            .map(|n| n as u32)
            .ok_or_else(|| format!("expected integer in 1..={max}").into()),
    }
}
fn schema(props: Value) -> Value {
    json!({"type":"object","properties":props,"additionalProperties":false})
}
fn list(full: bool, local_asset: Option<Value>, anatomy: bool) -> Value {
    if anatomy {
        return json!({"tools":[
            {"name":"engine_state","description":"Neutral CC0 envelope solver state and previous GPU benchmark.","inputSchema":schema(json!({}))},
            {"name":"engine_configure","description":"Configure neutral baseline motion/acceleration/LOD and diagnostic transfer, no external asset access.","inputSchema":schema(crate::anatomy::AnatomySession::schema())},
            {"name":"engine_step","description":"Advance baseline solver by fixed 120Hz steps, return tissue metrics.","inputSchema":schema(json!({"steps":{"type":"integer","minimum":1,"maximum":600}}))},
            {"name":"engine_benchmark","description":"Run bounded headless GPU benchmark on neutral anatomical envelope.","inputSchema":schema(json!({"frames":{"type":"integer","minimum":1,"maximum":600}}))}
        ]});
    }
    if let Some(local_schema) = local_asset {
        return json!({"tools":[
            {"name":"engine_state","description":"Local LocalAsset simulation settings and previous benchmark.","inputSchema":schema(json!({}))},
            {"name":"engine_configure","description":"Configure neutral baseline motion/acceleration/LOD/material diagnostics; no arbitrary asset path.","inputSchema":schema(local_schema)},
            {"name":"engine_step","description":"Advance body solver by fixed steps; GPU separate.","inputSchema":schema(json!({"steps":{"type":"integer","minimum":1,"maximum":600}}))},
            {"name":"engine_benchmark","description":"Independent full local LocalAsset dynamic GPU benchmark; measured imported asset transfer, no window/readback in throughput.","inputSchema":schema(json!({"frames":{"type":"integer","minimum":1,"maximum":600}}))}
        ]});
    }
    if full {
        return json!({"tools":[
            {"name":"engine_state","description":"Current full-body state and last benchmark.","inputSchema":schema(json!({}))},
            {"name":"engine_configure","description":"Configure full-body motion, clothing/armor proxy, LOD and quality.","inputSchema":schema(crate::full::FullParams::schema())},
            {"name":"engine_step","description":"Advance full body by fixed 120Hz steps; obtain joints, tissue and equipment metrics.","inputSchema":schema(json!({"steps":{"type":"integer","minimum":1,"maximum":600}}))},
            {"name":"engine_benchmark","description":"Independent bounded full-body GPU headless benchmark, excluding image readback and presentation.","inputSchema":schema(json!({"frames":{"type":"integer","minimum":1,"maximum":600}}))}
        ]});
    }
    json!({"tools":[
      {"name":"engine_state","description":"Current settings, live body metrics and latest independent benchmark.","inputSchema":schema(json!({}))},
      {"name":"engine_configure","description":"Change bounded simulation/render settings for this session; LOD change resets the body.","inputSchema":schema(json!({"width":{"type":"integer","minimum":64,"maximum":2160},"height":{"type":"integer","minimum":64,"maximum":2160},"detail":{"enum":["close","far"]},"angle_deg":{"type":"number","minimum":0,"maximum":135},"load_kg":{"type":"number","minimum":0,"maximum":20},"pressure_pa":{"type":"number","minimum":0,"maximum":12000},"skin_diffusion":{"type":"boolean"}}))},
      {"name":"engine_step","description":"Advance live body by fixed 1/120-second steps and return metrics, without a GPU or a window.","inputSchema":schema(json!({"steps":{"type":"integer","minimum":1,"maximum":600}}))},
      {"name":"engine_benchmark","description":"Run an independent headless animated arm benchmark on the real GPU; readback and presentation are excluded from FPS.","inputSchema":schema(json!({"frames":{"type":"integer","minimum":1,"maximum":600}}))}
    ]})
}
fn err(id: Value, code: i64, msg: impl AsRef<str>) -> Value {
    json!({"jsonrpc":"2.0","id":id,"error":{"code":code,"message":msg.as_ref()}})
}
impl Session {
    fn tool(&mut self, name: &str, a: &Value) -> RenderResult<Value> {
        if let Some(probe) = &mut self.probe {
            return probe.tool(name, a);
        }
        if let Some(band) = &mut self.band {
            return band.tool(name, a);
        }
        if let Some(anatomy) = &mut self.anatomy {
            return anatomy.tool(name, a);
        }
        if let Some(local_asset) = &mut self.local_asset {
            return local_asset.tool(name, a);
        }
        if let Some(full) = &mut self.full {
            return full.tool(name, a);
        }
        let obj = a.as_object().ok_or("arguments must be object")?;
        let only = |k: &str| -> RenderResult<()> {
            if obj.is_empty() || (!k.is_empty() && obj.keys().all(|v| v == k)) {
                Ok(())
            } else {
                Err("unexpected tool argument".into())
            }
        };
        match name {
            "engine_state" => {
                only("")?;
                Ok(
                    json!({"params":self.p.json(),"live":lab::metrics(&self.rig),"last_benchmark":self.last}),
                )
            }
            "engine_configure" => {
                let p = self.p.updated(a)?;
                if self.p.detail != p.detail {
                    self.rig = ArmRig::new(p.detail)
                }
                self.rig.set_skin_pressure_pa(p.pressure_pa)?;
                self.p = p;
                Ok(self.p.json())
            }
            "engine_step" => {
                only("steps")?;
                let n = bounded_int(obj.get("steps"), 1, 600)?;
                for _ in 0..n {
                    self.rig
                        .advance(1. / 120., self.p.angle_deg.to_radians(), self.p.load_kg)?;
                }
                Ok(lab::metrics(&self.rig))
            }
            "engine_benchmark" => {
                only("frames")?;
                let n = bounded_int(obj.get("frames"), 120, 600)?;
                let result = lab::benchmark(self.p.clone(), n)?;
                self.last = result.clone();
                Ok(result)
            }
            _ => Err("unknown tool".into()),
        }
    }
    fn dispatch(&mut self, r: Value) -> Option<Value> {
        let id = r.get("id").cloned().unwrap_or(Value::Null);
        let Some(method) = r["method"].as_str() else {
            return Some(err(id, -32600, "missing method"));
        };
        if r["jsonrpc"] != "2.0" {
            return Some(err(id, -32600, "expected JSON-RPC 2.0"));
        }
        if r.get("id").is_none() {
            if method == "notifications/initialized" && self.initialized {
                self.ready = true
            }
            return None;
        }
        if !(id.is_string() || id.is_i64() || id.is_u64()) {
            return Some(err(Value::Null, -32600, "invalid request id"));
        }
        let result = match method {
            "initialize" if !self.initialized => {
                if !r["params"]["protocolVersion"].is_string() {
                    return Some(err(id, -32602, "missing protocolVersion"));
                }
                self.initialized = true;
                json!({"protocolVersion":PROTOCOL,"capabilities":{"tools":{}},"serverInfo":{"name":"RabbitEngine","version":env!("CARGO_PKG_VERSION")}})
            }
            "initialize" => return Some(err(id, -32600, "already initialized")),
            "ping" => json!({}),
            _ if !self.ready => {
                return Some(err(
                    id,
                    -32002,
                    "initialize and send notifications/initialized first",
                ))
            }
            "tools/list" if self.probe.is_some() => json!({"tools":[
                 {"name":"engine_state","description":"Probe setup and live contact metrics.","inputSchema":schema(json!({}))},
                 {"name":"engine_configure","description":"Set probe parameters; specifying action explicitly triggers a single bounded contact action.","inputSchema":schema(crate::probe_protocol::schema())},
                 {"name":"engine_step","description":"Advance live contact simulation at fixed 120Hz.","inputSchema":schema(json!({"steps":{"type":"integer","minimum":1,"maximum":600}}))},
                 {"name":"engine_benchmark","description":"Independent GPU benchmark.","inputSchema":schema(json!({"frames":{"type":"integer","minimum":1,"maximum":600}}))}
            ]}),
            "tools/list" if self.band.is_some() => json!({"tools":[
                 {"name":"engine_state","description":"Band setup, last tissue metrics and last independent benchmark.","inputSchema":schema(json!({}))},
                 {"name":"engine_configure","description":"Set local band position, width, elastic force scale and shortening; the next step applies them.","inputSchema":schema(crate::band_protocol::schema())},
                 {"name":"engine_step","description":"Advance live contact simulation by a bounded number of 120 Hz steps.","inputSchema":schema(json!({"steps":{"type":"integer","minimum":1,"maximum":600}}))},
                 {"name":"engine_benchmark","description":"Independent headless scene benchmark with moving contact and GPU synchronization.","inputSchema":schema(json!({"frames":{"type":"integer","minimum":1,"maximum":600}}))}
            ]}),
            "tools/list" => list(
                self.full.is_some(),
                self.local_asset.as_ref().map(|session| session.schema()),
                self.anatomy.is_some(),
            ),
            "tools/call" => {
                let Some(name) = r["params"]["name"].as_str() else {
                    return Some(err(id, -32602, "missing tool name"));
                };
                if ![
                    "engine_state",
                    "engine_configure",
                    "engine_step",
                    "engine_benchmark",
                ]
                .contains(&name)
                {
                    return Some(err(id, -32602, "unknown tool name"));
                }
                let empty = json!({});
                let a = r["params"].get("arguments").unwrap_or(&empty);
                match self.tool(name, a) {
                    Ok(v) => {
                        json!({"content":[{"type":"text","text":v.to_string()}],"isError":false})
                    }
                    Err(e) => {
                        json!({"content":[{"type":"text","text":e.to_string()}],"isError":true})
                    }
                }
            }
            _ => return Some(err(id, -32601, "method not found")),
        };
        Some(json!({"jsonrpc":"2.0","id":id,"result":result}))
    }
}
pub fn serve(input: impl BufRead, output: impl Write) -> RenderResult<()> {
    serve_impl(input, output, Session::default())
}
pub fn serve_probe(input: impl BufRead, output: impl Write) -> RenderResult<()> {
    serve_impl(
        input,
        output,
        Session {
            probe: Some(Box::default()),
            ..Session::default()
        },
    )
}
pub fn serve_band(input: impl BufRead, output: impl Write) -> RenderResult<()> {
    serve_impl(
        input,
        output,
        Session {
            band: Some(Box::default()),
            ..Session::default()
        },
    )
}
pub fn serve_knight(input: impl BufRead, output: impl Write) -> RenderResult<()> {
    serve_impl(
        input,
        output,
        Session {
            full: Some(crate::full::FullSession::new()?),
            ..Session::default()
        },
    )
}
pub fn serve_local_asset(input: impl BufRead, output: impl Write) -> RenderResult<()> {
    serve_impl(
        input,
        output,
        Session {
            local_asset: Some(crate::local_asset_full::LocalSession::new()?),
            ..Session::default()
        },
    )
}
pub fn serve_local_sample(input: impl BufRead, output: impl Write) -> RenderResult<()> {
    serve_impl(
        input,
        output,
        Session {
            local_asset: Some(crate::local_asset_full::LocalSession::new_local_sample()?),
            ..Session::default()
        },
    )
}
pub fn serve_anatomy(input: impl BufRead, output: impl Write) -> RenderResult<()> {
    serve_impl(
        input,
        output,
        Session {
            anatomy: Some(crate::anatomy::AnatomySession::new()?),
            ..Session::default()
        },
    )
}
fn serve_impl(mut input: impl BufRead, mut output: impl Write, mut s: Session) -> RenderResult<()> {
    let mut buf = Vec::new();
    loop {
        use std::io::Read;
        buf.clear();
        // Limit a single physical JSON message; terminate rather than buffer arbitrary input.
        let n = input.by_ref().take(65_537).read_until(b'\n', &mut buf)?;
        if n == 0 {
            break;
        }
        if n > 65_536 {
            return Err("MCP message exceeds 64 KiB".into());
        }
        let response = match serde_json::from_slice::<Value>(&buf) {
            Ok(r) => s.dispatch(r),
            Err(_) => Some(err(Value::Null, -32700, "parse error")),
        };
        if let Some(r) = response {
            serde_json::to_writer(&mut output, &r)?;
            writeln!(output)?;
            output.flush()?;
        }
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mcp_handshake_and_state() {
        let input=vec![
json!({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":PROTOCOL,"capabilities":{},"clientInfo":{"name":"test","version":"1"}}}),
json!({"jsonrpc":"2.0","method":"notifications/initialized"}),
json!({"jsonrpc":"2.0","id":2,"method":"tools/list"}),
json!({"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"engine_configure","arguments":{"load_kg":1.5}}}),
json!({"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"engine_step","arguments":{"steps":120}}}),
json!({"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"engine_benchmark","arguments":{"frames":601}}}),
json!({"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"engine_state"}}),
].into_iter().map(|v|v.to_string()).collect::<Vec<_>>().join("\n");
        let mut out = Vec::new();
        serve(input.as_bytes(), &mut out).unwrap();
        let out: String = String::from_utf8(out).unwrap();
        let replies: Vec<Value> = out
            .lines()
            .map(|s| serde_json::from_str(s).unwrap())
            .collect();
        assert_eq!(replies.len(), 6);
        assert_eq!(replies[1]["result"]["tools"].as_array().unwrap().len(), 4);
        assert_eq!(replies[4]["result"]["isError"], true);
        let state: Value =
            serde_json::from_str(replies[5]["result"]["content"][0]["text"].as_str().unwrap())
                .unwrap();
        assert_eq!(state["live"]["load_kg"], 1.5);
        assert!(state["live"]["time_s"].as_f64().unwrap() > 0.99);
    }
}
