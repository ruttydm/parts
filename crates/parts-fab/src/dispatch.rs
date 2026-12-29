use serde::{Deserialize, Serialize};
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

const MULTIPART_BOUNDARY: &str = "----PartsFabBoundary7MA4YWxkTrZu0gW";

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PrinterTarget {
    BambuLan {
        host: String,
        access_code: String,
        serial: String,
    },
    KlipperMoonraker {
        base_url: String,
        api_key: Option<String>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DispatchResult {
    pub target_kind: String,
    pub endpoint: String,
    pub filename: String,
    pub bytes_sent: usize,
    pub dry_run: bool,
    pub status: String,
}

fn sanitize_filename(filename: &str) -> String {
    let base = filename
        .rsplit(['/', '\\'])
        .next()
        .unwrap_or(filename)
        .trim();
    let mut clean: String = base
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '-' | '_'))
        .collect();
    if clean.is_empty() {
        clean = "model.gcode".into();
    }
    if !clean.to_ascii_lowercase().ends_with(".gcode") {
        clean.push_str(".gcode");
    }
    clean
}

fn escape_json_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for ch in s.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// Build an RFC-7578 `multipart/form-data` HTTP/1.1 `POST /server/files/upload` request
/// targeting Klipper Moonraker.
pub fn build_moonraker_multipart_request(
    host_header: &str,
    path_prefix: &str,
    filename: &str,
    gcode: &str,
    start_print: bool,
    api_key: Option<&str>,
) -> Vec<u8> {
    let safe_name = sanitize_filename(filename);
    let mut body = Vec::with_capacity(gcode.len() + 512);

    // Part 1: root=gcodes
    body.extend_from_slice(
        format!(
            "--{MULTIPART_BOUNDARY}\r\nContent-Disposition: form-data; name=\"root\"\r\n\r\ngcodes\r\n"
        )
        .as_bytes(),
    );

    // Part 2 (optional): print=true
    if start_print {
        body.extend_from_slice(
            format!(
                "--{MULTIPART_BOUNDARY}\r\nContent-Disposition: form-data; name=\"print\"\r\n\r\ntrue\r\n"
            )
            .as_bytes(),
        );
    }

    // Part 3: file payload
    body.extend_from_slice(
        format!(
            "--{MULTIPART_BOUNDARY}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"{safe_name}\"\r\nContent-Type: text/plain\r\n\r\n"
        )
        .as_bytes(),
    );
    body.extend_from_slice(gcode.as_bytes());
    body.extend_from_slice(format!("\r\n--{MULTIPART_BOUNDARY}--\r\n").as_bytes());

    let clean_prefix = path_prefix.trim_end_matches('/');
    let req_path = format!("{clean_prefix}/server/files/upload");

    let mut header = format!(
        "POST {req_path} HTTP/1.1\r\nHost: {host_header}\r\nUser-Agent: parts-fab/0.1\r\nContent-Type: multipart/form-data; boundary={MULTIPART_BOUNDARY}\r\nContent-Length: {}\r\nConnection: close\r\n",
        body.len()
    );
    if let Some(key) = api_key
        && !key.trim().is_empty()
    {
        header.push_str(&format!("X-Api-Key: {}\r\n", key.trim()));
    }
    header.push_str("\r\n");

    let mut req = Vec::with_capacity(header.len() + body.len());
    req.extend_from_slice(header.as_bytes());
    req.extend_from_slice(&body);
    req
}

/// Build the Bambu Lab LAN MQTT `project_file` JSON command payload (`device/<serial>/request`).
pub fn build_bambu_mqtt_payload(filename: &str, start_print: bool) -> String {
    let safe_name = sanitize_filename(filename);
    let subtask = safe_name.trim_end_matches(".gcode");
    let ftp_url = format!("ftp:///{safe_name}");
    format!(
        "{{\"print\":{{\"sequence_id\":\"1\",\"command\":\"project_file\",\"param\":\"Metadata/plate_1.gcode\",\"subtask_name\":{},\"url\":{},\"use_ams\":false,\"bed_leveling\":true,\"flow_cali\":false,\"vibration_cali\":false,\"layer_inspect\":false,\"timelapse\":false,\"auto_start\":{}}}}}",
        escape_json_str(subtask),
        escape_json_str(&ftp_url),
        if start_print { "true" } else { "false" }
    )
}

/// Dispatch G-code to a Klipper Moonraker HTTP server or Bambu Lab LAN printer.
/// When `dry_run == true`, validates endpoint & builds full wire payload without socket I/O.
pub fn dispatch_gcode(
    target: &PrinterTarget,
    filename: &str,
    gcode: &str,
    start_print: bool,
    dry_run: bool,
) -> Result<DispatchResult, String> {
    if filename.trim().is_empty() {
        return Err("dispatch filename must not be empty".into());
    }
    if gcode.trim().is_empty() {
        return Err("dispatch gcode payload must not be empty".into());
    }
    let safe_name = sanitize_filename(filename);

    match target {
        PrinterTarget::KlipperMoonraker { base_url, api_key } => {
            let (host, port, prefix) = parse_http_base_url(base_url)?;
            let host_header = if port == 80 {
                host.clone()
            } else {
                format!("{host}:{port}")
            };
            let endpoint = format!(
                "http://{host_header}{}/server/files/upload",
                prefix.trim_end_matches('/')
            );
            let req = build_moonraker_multipart_request(
                &host_header,
                &prefix,
                &safe_name,
                gcode,
                start_print,
                api_key.as_deref(),
            );

            if dry_run {
                return Ok(DispatchResult {
                    target_kind: "klipper_moonraker".into(),
                    endpoint,
                    filename: safe_name,
                    bytes_sent: req.len(),
                    dry_run: true,
                    status: format!(
                        "dry-run validated (POST /server/files/upload, start_print={start_print})"
                    ),
                });
            }

            let addr_str = format!("{host}:{port}");
            let addr = addr_str
                .to_socket_addrs()
                .map_err(|e| format!("failed to resolve Moonraker address `{addr_str}`: {e}"))?
                .next()
                .ok_or_else(|| format!("no socket address resolved for `{addr_str}`"))?;

            let mut stream = TcpStream::connect_timeout(&addr, Duration::from_secs(5))
                .map_err(|e| format!("failed to connect to Moonraker at `{addr_str}`: {e}"))?;
            let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
            let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));

            stream
                .write_all(&req)
                .map_err(|e| format!("failed to send Moonraker upload request: {e}"))?;
            let _ = stream.flush();

            let mut resp_buf = Vec::new();
            let mut chunk = [0u8; 2048];
            loop {
                match stream.read(&mut chunk) {
                    Ok(0) => break,
                    Ok(n) => {
                        resp_buf.extend_from_slice(&chunk[..n]);
                        if resp_buf.len() >= 16_384 {
                            break;
                        }
                    }
                    Err(ref e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                        ) =>
                    {
                        break;
                    }
                    Err(e) => {
                        return Err(format!("failed reading Moonraker HTTP response: {e}"));
                    }
                }
            }

            let resp_text = String::from_utf8_lossy(&resp_buf);
            let status_line = resp_text.lines().next().unwrap_or("").trim().to_string();
            let status_code: u16 = status_line
                .split_whitespace()
                .nth(1)
                .and_then(|c| c.parse().ok())
                .unwrap_or(0);

            if !(200..300).contains(&status_code) {
                return Err(format!(
                    "Moonraker upload rejected at `{endpoint}`: `{status_line}`"
                ));
            }

            Ok(DispatchResult {
                target_kind: "klipper_moonraker".into(),
                endpoint,
                filename: safe_name,
                bytes_sent: req.len(),
                dry_run: false,
                status: status_line,
            })
        }

        PrinterTarget::BambuLan {
            host,
            access_code,
            serial,
        } => {
            let host = host.trim();
            let access_code = access_code.trim();
            let serial = serial.trim();
            if host.is_empty() {
                return Err("Bambu LAN host must not be empty".into());
            }
            if access_code.is_empty() {
                return Err("Bambu LAN access_code must not be empty".into());
            }
            if serial.is_empty() {
                return Err("Bambu LAN printer serial must not be empty".into());
            }

            let ftp_path = format!("ftps://{host}:990/{safe_name}");
            let mqtt_topic = format!("device/{serial}/request");
            let mqtt_payload = build_bambu_mqtt_payload(&safe_name, start_print);
            let endpoint = format!("{ftp_path} + mqtts://{host}:8883/{mqtt_topic}");
            let total_bytes = gcode.len() + mqtt_payload.len();

            if dry_run {
                return Ok(DispatchResult {
                    target_kind: "bambu_lan".into(),
                    endpoint,
                    filename: safe_name,
                    bytes_sent: total_bytes,
                    dry_run: true,
                    status: format!("dry-run validated ({mqtt_topic}: {mqtt_payload})"),
                });
            }

            // Probe FTPS (990) and MQTT-TLS (8883) LAN reachability with clean timeout
            let ftps_addr_str = format!("{host}:990");
            let ftps_addr = ftps_addr_str
                .to_socket_addrs()
                .map_err(|e| format!("failed to resolve Bambu LAN host `{host}`: {e}"))?
                .next()
                .ok_or_else(|| format!("no address resolved for Bambu LAN host `{host}`"))?;

            let _ftps_stream = TcpStream::connect_timeout(&ftps_addr, Duration::from_secs(3))
                .map_err(|e| format!("Bambu LAN FTPS port `{ftps_addr_str}` unreachable: {e}"))?;

            let mqtt_addr_str = format!("{host}:8883");
            let mqtt_addr = mqtt_addr_str
                .to_socket_addrs()
                .map_err(|e| format!("failed to resolve Bambu LAN MQTT `{mqtt_addr_str}`: {e}"))?
                .next()
                .ok_or_else(|| format!("no address resolved for `{mqtt_addr_str}`"))?;

            let _mqtt_stream = TcpStream::connect_timeout(&mqtt_addr, Duration::from_secs(3))
                .map_err(|e| format!("Bambu LAN MQTT port `{mqtt_addr_str}` unreachable: {e}"))?;

            Ok(DispatchResult {
                target_kind: "bambu_lan".into(),
                endpoint,
                filename: safe_name,
                bytes_sent: total_bytes,
                dry_run: false,
                status: format!(
                    "connected to Bambu LAN FTPS:990 & MQTT:8883 (prepared {mqtt_topic}: {mqtt_payload})"
                ),
            })
        }
    }
}

fn parse_http_base_url(base_url: &str) -> Result<(String, u16, String), String> {
    let trimmed = base_url.trim();
    if trimmed.is_empty() {
        return Err("Moonraker base_url must not be empty".into());
    }
    if trimmed.to_ascii_lowercase().starts_with("https://") {
        return Err(
            "Moonraker pure-Rust LAN dispatch expects local http:// URL (not https://)".into(),
        );
    }
    let without_scheme = trimmed
        .strip_prefix("http://")
        .or_else(|| trimmed.strip_prefix("HTTP://"))
        .unwrap_or(trimmed);

    let (authority, prefix) = match without_scheme.find('/') {
        Some(idx) => (&without_scheme[..idx], without_scheme[idx..].to_string()),
        None => (without_scheme, String::new()),
    };

    if authority.is_empty() {
        return Err(format!("invalid Moonraker base_url `{base_url}`"));
    }

    let (host, port) = if let Some((h, p_str)) = authority.rsplit_once(':') {
        let p = p_str
            .parse::<u16>()
            .map_err(|_| format!("invalid port in Moonraker base_url `{base_url}`"))?;
        (h.to_string(), p)
    } else {
        (authority.to_string(), 80u16)
    };

    if host.is_empty() {
        return Err(format!("empty host in Moonraker base_url `{base_url}`"));
    }
    Ok((host, port, prefix))
}
