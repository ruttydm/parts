//! Little-endian, mono, uncompressed RIFF/WAVE.
#![forbid(unsafe_code)]

use std::{io, path::Path};

/// Normalize finite samples to one count below full scale. NaN and infinity
/// become silence. An unrepresentable RIFF size or rate yields an empty vector.
pub fn encode_wav_pcm16(samples: &[f32], sample_rate_hz: u32) -> Vec<u8> {
    let Some(byte_rate) = sample_rate_hz.checked_mul(2).filter(|r| *r > 0) else {
        return Vec::new();
    };
    let Some(data_len) = u32::try_from(samples.len())
        .ok()
        .and_then(|n| n.checked_mul(2))
        .filter(|&n| n <= u32::MAX - 36 && (n as usize).checked_add(44).is_some())
    else {
        return Vec::new();
    };
    let mut bytes = Vec::with_capacity(44 + data_len as usize);
    bytes.extend_from_slice(b"RIFF");
    bytes.extend_from_slice(&(36 + data_len).to_le_bytes());
    bytes.extend_from_slice(b"WAVEfmt ");
    bytes.extend_from_slice(&16_u32.to_le_bytes());
    bytes.extend_from_slice(&1_u16.to_le_bytes()); // PCM
    bytes.extend_from_slice(&1_u16.to_le_bytes()); // mono
    bytes.extend_from_slice(&sample_rate_hz.to_le_bytes());
    bytes.extend_from_slice(&byte_rate.to_le_bytes());
    bytes.extend_from_slice(&2_u16.to_le_bytes());
    bytes.extend_from_slice(&16_u16.to_le_bytes());
    bytes.extend_from_slice(b"data");
    bytes.extend_from_slice(&data_len.to_le_bytes());
    let peak = samples
        .iter()
        .copied()
        .filter(|v| v.is_finite())
        .map(f32::abs)
        .fold(0., f32::max);
    for &v in samples {
        let pcm = if peak > 0. && v.is_finite() {
            ((v / peak) * 32766.).round() as i16
        } else {
            0
        };
        bytes.extend_from_slice(&pcm.to_le_bytes());
    }
    bytes
}

pub fn write_wav_file(
    path: impl AsRef<Path>,
    samples: &[f32],
    sample_rate_hz: u32,
) -> io::Result<()> {
    let bytes = encode_wav_pcm16(samples, sample_rate_hz);
    if bytes.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "Invalid RIFF length or sample rate",
        ));
    }
    std::fs::write(path, bytes)
}
