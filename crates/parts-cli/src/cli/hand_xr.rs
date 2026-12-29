#![forbid(unsafe_code)]

use super::output;
use crate::hand::*;
use serde_json::{Value, json};
use std::path::Path;

pub(super) fn run(verb: &str, args: &[String]) -> i32 {
    let json = output::has_json_flag(args);
    let params: Vec<_> = args
        .iter()
        .map(String::as_str)
        .filter(|s| *s != "--json")
        .collect();
    let result = match (verb, params.as_slice()) {
        (_, ["status"]) => status(verb == "hand"),
        ("hand", ["setup"]) => models(None, true),
        ("hand", ["setup", "--dir", dir]) if !dir.is_empty() => models(Some(Path::new(dir)), true),
        ("hand", ["mode", mode @ ("spatial" | "desktop" | "off")]) => {
            let cmd = match *mode {
                "spatial" => SPATIAL,
                "desktop" => DESKTOP,
                _ => OFF,
            };
            return send(cmd, json);
        }
        ("xr", ["recenter"]) => return send(RECENTER, json),
        _ => {
            return output::emit_cli_error(
                json,
                "USAGE",
                if verb == "hand" {
                    "parts hand status | setup [--dir <path>] | mode <spatial|desktop|off> [--json]"
                } else {
                    "parts xr status | recenter [--json]"
                },
                None,
                &[],
                &[],
            );
        }
    };
    if json {
        return output::emit_json(&result);
    }
    if let Some(available) = result["available"].as_bool() {
        let socket = result["socket"].as_str().unwrap_or("no Unix socket");
        let udp = result["udp"].as_str().unwrap_or_default();
        output::outln!("Holos · {socket} · UDP {udp}");
        if available {
            output::outln!(
                "Protocol v{} · glasses connected {}",
                result["v"],
                result["connected"]
            );
            if verb == "hand" {
                let h = &result["hands"];
                output::outln!(
                    "Hands · {} · {} · active {} · {} fps · {} tracked · {}",
                    h["mode"].as_str().unwrap_or_default(),
                    h["source"].as_str().unwrap_or_default(),
                    h["active"],
                    h["fps"],
                    h["hands"].as_array().map_or(0, Vec::len),
                    h["gesture"]["kind"].as_str().unwrap_or_default()
                );
                if let Some(error) = h["error"].as_str() {
                    output::outln!("{error}");
                }
            } else {
                output::outln!(
                    "Device {} · worn {} · relative angles {}",
                    result["device"],
                    result["worn"]["worn"],
                    result["pose"]["relative_deg"]
                );
            }
        }
    }
    for model in result["models"].as_array().into_iter().flatten() {
        output::outln!(
            "{} · SHA-256 {}",
            model["path"].as_str().unwrap_or_default(),
            model["status"].as_str().unwrap_or_default()
        );
    }
    if let Some(commands) = result["commands"].as_array()
        && !commands.is_empty()
    {
        output::outln!("To install the missing or unverified Apache-2.0 models, run");
        for command in commands.iter().filter_map(Value::as_str) {
            output::outln!("{command}");
        }
    }
    for key in ["error", "model_error"] {
        if let Some(error) = result[key].as_str() {
            output::outln!("{error}");
        }
    }
    0
}

fn send(cmd: &str, json: bool) -> i32 {
    match send_holos_command(cmd) {
        Ok(()) => {
            if json {
                output::emit_json(
                    &json!({"sent":true,"command":serde_json::from_str::<Value>(cmd).unwrap()}),
                )
            } else {
                output::outln!("Sent to Holos · {cmd}");
                0
            }
        }
        Err(err) => output::emit_cli_error(json, "HOLOS", &err.to_string(), None, &[], &[]),
    }
}

/// Shared read-only response for MCP and CLI. Camera availability and glasses
/// connection are independent (a webcam may be active without an HMD).
pub(crate) fn status(hand: bool) -> Value {
    let result = probe_holos_once(250);
    let mut report = json!({
        "socket":discover_holos_socket(),"udp":udp_address(),"daemon":"https://github.com/ruttydm/holos",
        "available":result.is_ok(),"error":result.as_ref().err().map(|e|e.to_string()),
        "connected":result.as_ref().is_ok_and(|s|s.connected),
    });
    let state = result.unwrap_or_default();
    report["v"] = json!(state.v);
    report["ts_ms"] = json!(state.ts_ms);
    report["device"] = json!(state.device);
    report["worn"] = json!(state.worn);
    if hand {
        report["hands"] = json!(state.hands);
        let mut files = models(None, false);
        report["models"] = files["models"].take();
        report["models_verified"] = files["verified"].take();
        report["model_error"] = files["error"].take();
    } else {
        report["pose"] = json!(state.pose);
    }
    report
}

fn models(dir: Option<&Path>, setup: bool) -> Value {
    let (shared, target) = match (dir, model_dirs()) {
        (Some(dir), _) => (None, dir.to_owned()),
        (None, Some([holos, parts])) => (Some(holos), parts),
        _ => {
            return json!({"models":[],"commands":[],"verified":false,"error":"Set HOME or use --dir"});
        }
    };
    let mut files = Vec::new();
    let mut commands = Vec::new();
    let mut verified = true;
    for (model, expected) in [(PALM_MODEL, PALM_SHA256), (HAND_MODEL, HAND_SHA256)] {
        let local = target.join(model);
        let mut paths = Vec::new();
        if let Some(shared) = &shared {
            paths.push(shared.join(model));
        }
        paths.push(local.clone());
        let mut candidates = paths
            .iter()
            .filter(|p| p.is_file())
            .map(|p| (p, model_hash(p)));
        let mut chosen = candidates.next().unwrap_or((&local, None));
        if chosen.1.as_deref() != Some(expected)
            && let Some(valid) = candidates.find(|(_, hash)| hash.as_deref() == Some(expected))
        {
            chosen = valid;
        }
        let (path, actual) = chosen;
        let ok = actual.as_deref() == Some(expected);
        let status = if ok {
            "verified"
        } else if path.exists() {
            "invalid"
        } else {
            "missing"
        };
        files.push(json!({"path":path,"searched":paths,"sha256":actual,"expected_sha256":expected,"verified":ok,"status":status}));
        verified &= ok;
        if setup && !ok {
            commands.push(install_command(&target, model, expected));
        }
    }
    json!({"models":files,"verified":verified,"commands":commands})
}

fn install_command(target: &Path, model: &str, expected: &str) -> String {
    let subdir = model.trim_end_matches("_2023feb.onnx");
    let url = format!(
        "https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/{subdir}/{model}"
    );
    let target = target.to_string_lossy().replace('\'', "'\"'\"'");
    format!(
        "(mkdir -p -- '{target}' && cd -- '{target}' && curl -fsSL '{url}' -o {model}.part && echo '{expected}  {model}.part' | sha256sum -c - && mv -- {model}.part {model})"
    )
}

fn model_hash(path: &Path) -> Option<String> {
    use std::io::Read;
    // Both models are under 5 MiB. Bound reads even if a file is replaced.
    let mut data = Vec::new();
    std::fs::File::open(path)
        .ok()?
        .take(8 * 1024 * 1024)
        .read_to_end(&mut data)
        .ok()?;
    Some(sha256(data))
}

// FIPS 180-4 SHA-256, one-shot for bounded local model files. Verification
// works offline on every platform, including hosts without sha256sum.
fn sha256(mut bytes: Vec<u8>) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h = [
        0x6a09e667u32,
        0xbb67ae85,
        0x3c6ef372,
        0xa54ff53a,
        0x510e527f,
        0x9b05688c,
        0x1f83d9ab,
        0x5be0cd19,
    ];
    let bits = bytes.len() as u64 * 8;
    bytes.push(128);
    while bytes.len() % 64 != 56 {
        bytes.push(0);
    }
    bytes.extend_from_slice(&bits.to_be_bytes());
    for block in bytes.as_chunks::<64>().0 {
        let mut w = [0u32; 64];
        for (word, chunk) in w.iter_mut().zip(block.as_chunks::<4>().0) {
            *word = u32::from_be_bytes(*chunk);
        }
        for i in 16..64 {
            let x = w[i - 15];
            let y = w[i - 2];
            let s0 = x.rotate_right(7) ^ x.rotate_right(18) ^ (x >> 3);
            let s1 = y.rotate_right(17) ^ y.rotate_right(19) ^ (y >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut z] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ (!e & g);
            let t1 = z
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let t2 = s0.wrapping_add((a & b) ^ (a & c) ^ (b & c));
            [a, b, c, d, e, f, g, z] = [t1.wrapping_add(t2), a, b, c, d.wrapping_add(t1), e, f, g];
        }
        for (word, v) in h.iter_mut().zip([a, b, c, d, e, f, g, z]) {
            *word = word.wrapping_add(v);
        }
    }
    use std::fmt::Write;
    let mut result = String::new();
    for x in h {
        write!(&mut result, "{x:08x}").unwrap();
    }
    result
}

#[cfg(test)]
mod tests {
    #[test]
    fn known_sha256_vectors() {
        assert_eq!(
            super::sha256(b"abc".to_vec()),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            super::sha256(vec![b'a'; 1_000_000]),
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"
        );
    }
}
