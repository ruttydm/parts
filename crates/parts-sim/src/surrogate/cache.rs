//! PSRG v1: little-endian IEEE-754 weights, implicit layer shapes, trailing
//! CRC-32. The checksum detects accidental damage, not file authenticity.
#![forbid(unsafe_code)]
use super::{
    Domain, RelativeL2, TrainedSurrogate,
    conformal::Calibration,
    deeponet::{BASIS, DeepONet, RANK, WIDTH},
    tensor::Dense,
};

const MAGIC: &[u8; 5] = b"PSRG\x01";

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & (0u32.wrapping_sub(crc & 1)));
        }
    }
    !crc
}

struct Reader<'a>(&'a [u8]);
impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        let (data, tail) = self.0.split_at_checked(n).ok_or("truncated surrogate")?;
        self.0 = tail;
        Ok(data)
    }

    fn count(&mut self) -> Result<usize, String> {
        let bytes = self.take(8)?.try_into().map_err(|_| "invalid count")?;
        usize::try_from(u64::from_le_bytes(bytes)).map_err(|_| "count out of range".into())
    }

    fn float(&mut self) -> Result<f32, String> {
        let v = f32::from_le_bytes(self.take(4)?.try_into().map_err(|_| "invalid float")?);
        if !v.is_finite() {
            return Err("non-finite surrogate data".into());
        }
        Ok(v)
    }

    fn array<const N: usize>(&mut self) -> Result<[f32; N], String> {
        let mut a = [0.0; N];
        for v in &mut a {
            *v = self.float()?;
        }
        Ok(a)
    }

    fn metric(&mut self) -> Result<RelativeL2, String> {
        let m = RelativeL2 {
            globals: self.array::<5>()?.into(),
            field: self.float()?,
            designs: self.count()?,
            field_designs: self.count()?,
        };
        if m.field_designs == 0
            || m.field_designs > m.designs
            || m.field < 0.0
            || m.globals.as_array().iter().any(|&v| v < 0.0)
        {
            return Err("invalid surrogate metrics".into());
        }
        Ok(m)
    }

    fn dense(&mut self, inputs: usize, outputs: usize) -> Result<Dense, String> {
        let data = (0..(inputs + 1) * outputs)
            .map(|_| self.float())
            .collect::<Result<_, _>>()?;
        Ok(Dense { inputs, data })
    }

    fn model(&mut self, n: usize) -> Result<DeepONet, String> {
        let branch = self.dense(n, WIDTH)?;
        let coeff = self.dense(WIDTH, RANK)?;
        let mut trunk = [[0.0; BASIS]; RANK];
        for row in &mut trunk {
            *row = self.array()?;
        }
        Ok(DeepONet {
            branch,
            coeff,
            trunk,
            bias: self.float()?,
            heads: self.dense(n + WIDTH, 5)?,
        })
    }
}

fn floats(out: &mut Vec<u8>, values: &[f32]) {
    for v in values {
        out.extend(v.to_le_bytes());
    }
}

impl TrainedSurrogate {
    /// Serialize a .surrogate.bin sidecar without optimizer state or training samples.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut out = MAGIC.to_vec();
        out.push(u8::from(self.domain.bearing));
        out.extend((self.domain.bounds.len() as u64).to_le_bytes());
        for (name, lo, hi) in &self.domain.bounds {
            out.extend((name.len() as u64).to_le_bytes());
            out.extend(name.as_bytes());
            floats(&mut out, &[*lo, *hi]);
        }
        for m in [&self.train, &self.validation] {
            floats(&mut out, &m.globals.as_array());
            floats(&mut out, &[m.field]);
            out.extend((m.designs as u64).to_le_bytes());
            out.extend((m.field_designs as u64).to_le_bytes());
        }
        floats(&mut out, &self.validation_coverage_90.as_array());
        let c = &self.calibration;
        floats(&mut out, &c.radius);
        floats(&mut out, &c.spread_limit);
        floats(&mut out, &[c.field_radius, c.field_limit]);
        for m in &self.models {
            floats(&mut out, &m.branch.data);
            floats(&mut out, &m.coeff.data);
            floats(&mut out, m.trunk.as_flattened());
            floats(&mut out, &[m.bias]);
            floats(&mut out, &m.heads.data);
        }
        out.extend(crc32(&out).to_le_bytes());
        out
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self, String> {
        let (payload, check) = bytes.split_last_chunk::<4>().ok_or("truncated checksum")?;
        if crc32(payload) != u32::from_le_bytes(*check) {
            return Err("surrogate checksum mismatch".into());
        }
        let mut r = Reader(
            payload
                .strip_prefix(MAGIC)
                .ok_or("unsupported surrogate header")?,
        );
        let bearing = match r.take(1)? {
            [0] => false,
            [1] => true,
            _ => return Err("invalid domain".into()),
        };
        let count = r.count()?;
        if !(1..=256).contains(&count) {
            return Err("invalid parameter count".into());
        }
        let mut domain = Domain {
            bounds: vec![],
            bearing,
        };
        for _ in 0..count {
            let len = r.count()?;
            let name = std::str::from_utf8(r.take(len)?).map_err(|_| "invalid parameter name")?;
            let [lo, hi] = r.array()?;
            if name.is_empty()
                || hi < lo
                || !(hi - lo).is_finite()
                || domain.bounds.iter().any(|(s, _, _)| s == name)
            {
                return Err("invalid parameter bounds".into());
            }
            domain.bounds.push((name.into(), lo, hi));
        }
        let train = r.metric()?;
        let validation = r.metric()?;
        let coverage = r.array::<5>()?;
        if coverage.iter().any(|v| !(0.0..=1.0).contains(v)) {
            return Err("invalid coverage".into());
        }
        let calibration = Calibration {
            radius: r.array()?,
            spread_limit: r.array()?,
            field_radius: r.float()?,
            field_limit: r.float()?,
        };
        if calibration
            .radius
            .iter()
            .chain(&calibration.spread_limit)
            .any(|&v| v < 0.0)
            || !(0.0..=1.0).contains(&calibration.field_radius)
            || calibration.field_limit < 0.0
        {
            return Err("invalid calibration".into());
        }
        let n = count * 2 + usize::from(bearing);
        let models = [r.model(n)?, r.model(n)?, r.model(n)?];
        if !r.0.is_empty() {
            return Err("trailing surrogate data".into());
        }
        Ok(Self {
            domain,
            models,
            calibration,
            train,
            validation,
            validation_coverage_90: coverage.into(),
        })
    }
}
