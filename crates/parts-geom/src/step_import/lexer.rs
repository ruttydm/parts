//! ISO 10303-21 statements, entity graphs and typed STEP values.

use std::collections::HashMap;

#[derive(Debug, Clone)]
pub(super) enum StepVal {
    Ref(usize),
    Int(i64),
    Float(f64),
    Str(String),
    Enum(String),
    Null,
    Derived,
    List(Vec<StepVal>),
    Typed(Vec<StepVal>),
}

impl StepVal {
    pub(super) fn as_ref(&self) -> Option<usize> {
        match self {
            Self::Ref(id) => Some(*id),
            _ => None,
        }
    }

    pub(super) fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Float(v) => Some(*v),
            Self::Int(v) => Some(*v as f64),
            Self::Typed(args) if args.len() == 1 => args[0].as_f64(),
            _ => None,
        }
    }

    pub(super) fn as_usize(&self) -> Option<usize> {
        match self {
            Self::Int(v) if *v >= 0 => Some(*v as usize),
            Self::Float(v) if *v >= 0.0 && (v.round() - v).abs() < 1e-6 => Some(v.round() as usize),
            _ => None,
        }
    }

    pub(super) fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub(super) fn as_enum(&self) -> Option<&str> {
        match self {
            Self::Enum(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub(super) fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Enum(s) if s == "T" => Some(true),
            Self::Enum(s) if s == "F" => Some(false),
            _ => None,
        }
    }

    pub(super) fn as_list(&self) -> Option<&[StepVal]> {
        match self {
            Self::List(v) => Some(v.as_slice()),
            _ => None,
        }
    }

    pub(super) fn collect_refs(&self, out: &mut Vec<usize>) {
        match self {
            Self::Ref(id) => out.push(*id),
            Self::List(items) | Self::Typed(items) => {
                for it in items {
                    it.collect_refs(out);
                }
            }
            _ => {}
        }
    }
}

#[derive(Debug, Clone)]
pub(super) enum StepEntity {
    Simple { kind: String, args: Vec<StepVal> },
    Complex(Vec<(String, Vec<StepVal>)>),
}

impl StepEntity {
    pub(super) fn kind(&self) -> Option<&str> {
        match self {
            Self::Simple { kind, .. } => Some(kind.as_str()),
            Self::Complex(_) => None,
        }
    }

    pub(super) fn simple_args(&self) -> Option<&[StepVal]> {
        match self {
            Self::Simple { args, .. } => Some(args.as_slice()),
            Self::Complex(_) => None,
        }
    }

    pub(super) fn has_sub(&self, name: &str) -> bool {
        match self {
            Self::Simple { kind, .. } => kind == name,
            Self::Complex(subs) => subs.iter().any(|(k, _)| k == name),
        }
    }

    pub(super) fn sub_args(&self, name: &str) -> Option<&[StepVal]> {
        match self {
            Self::Simple { kind, args } if kind == name => Some(args.as_slice()),
            Self::Complex(subs) => subs
                .iter()
                .find(|(k, _)| k == name)
                .map(|(_, a)| a.as_slice()),
            _ => None,
        }
    }

    pub(super) fn all_refs(&self) -> Vec<usize> {
        let mut out = Vec::new();
        match self {
            Self::Simple { args, .. } => {
                for a in args {
                    a.collect_refs(&mut out);
                }
            }
            Self::Complex(subs) => {
                for (_, args) in subs {
                    for a in args {
                        a.collect_refs(&mut out);
                    }
                }
            }
        }
        out
    }

    pub(super) fn first_string(&self) -> Option<&str> {
        match self {
            Self::Simple { args, .. } => args.first().and_then(StepVal::as_str),
            Self::Complex(subs) => subs
                .iter()
                .find_map(|(_, args)| args.first().and_then(StepVal::as_str)),
        }
    }
}

/// Strip `/* ... */` comments (including multi-line) strictly outside STEP single-quoted strings.
fn strip_step_comments(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    let mut in_str = false;

    while i < bytes.len() {
        if !in_str && i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(bytes.len());
            out.push(' ');
            continue;
        }
        if bytes[i] == b'\'' {
            out.push('\'');
            if in_str && i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                out.push('\'');
                i += 2;
                continue;
            }
            in_str = !in_str;
            i += 1;
            continue;
        }
        // Preserve UTF-8 characters safely
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

/// Split DATA section into semicolon-terminated statements, joining multi-line entities cleanly.
fn split_step_statements(data: &str) -> Vec<String> {
    let mut stmts = Vec::new();
    let mut cur = String::new();
    let mut in_str = false;
    let mut chars = data.chars().peekable();

    while let Some(ch) = chars.next() {
        if ch == '\'' {
            cur.push(ch);
            if in_str && chars.peek() == Some(&'\'') {
                cur.push(chars.next().unwrap());
                continue;
            }
            in_str = !in_str;
            continue;
        }
        if ch == ';' && !in_str {
            let trimmed = cur.trim();
            if !trimmed.is_empty() {
                stmts.push(trimmed.to_string());
            }
            cur.clear();
        } else if ch == '\r' || ch == '\n' {
            if !in_str {
                cur.push(' ');
            }
        } else {
            cur.push(ch);
        }
    }
    stmts
}

struct StepParser<'a> {
    src: &'a str,
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> StepParser<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            src,
            bytes: src.as_bytes(),
            pos: 0,
        }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn parse_ident(&mut self) -> Option<String> {
        self.skip_ws();
        let start = self.pos;
        while self.pos < self.bytes.len()
            && (self.bytes[self.pos].is_ascii_alphanumeric() || self.bytes[self.pos] == b'_')
        {
            self.pos += 1;
        }
        if self.pos > start {
            Some(self.src[start..self.pos].to_ascii_uppercase())
        } else {
            None
        }
    }

    fn parse_entity(&mut self) -> Option<StepEntity> {
        self.skip_ws();
        if self.peek() == Some(b'(') {
            // Complex compound entity: ( SUB1(...) SUB2(...) ... )
            self.pos += 1;
            let mut subs = Vec::new();
            loop {
                self.skip_ws();
                match self.peek() {
                    None | Some(b')') => {
                        if self.peek() == Some(b')') {
                            self.pos += 1;
                        }
                        break;
                    }
                    _ => {
                        let name = self.parse_ident()?;
                        let args = self.parse_arg_list()?;
                        subs.push((name, args));
                    }
                }
            }
            if subs.is_empty() {
                None
            } else {
                Some(StepEntity::Complex(subs))
            }
        } else {
            let kind = self.parse_ident()?;
            let args = self.parse_arg_list()?;
            Some(StepEntity::Simple { kind, args })
        }
    }

    fn parse_arg_list(&mut self) -> Option<Vec<StepVal>> {
        self.skip_ws();
        if self.peek() != Some(b'(') {
            return None;
        }
        self.pos += 1;
        let mut out = Vec::new();
        loop {
            self.skip_ws();
            match self.peek() {
                None => return None,
                Some(b')') => {
                    self.pos += 1;
                    return Some(out);
                }
                _ => {
                    let v = self.parse_val()?;
                    out.push(v);
                    self.skip_ws();
                    if self.peek() == Some(b',') {
                        self.pos += 1;
                    } else if self.peek() == Some(b')') {
                        self.pos += 1;
                        return Some(out);
                    } else {
                        return None;
                    }
                }
            }
        }
    }

    fn parse_val(&mut self) -> Option<StepVal> {
        self.skip_ws();
        let b = self.peek()?;
        match b {
            b'$' => {
                self.pos += 1;
                Some(StepVal::Null)
            }
            b'*' => {
                self.pos += 1;
                Some(StepVal::Derived)
            }
            b'#' => {
                self.pos += 1;
                let start = self.pos;
                while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                    self.pos += 1;
                }
                let id: usize = self.src[start..self.pos].parse().ok()?;
                Some(StepVal::Ref(id))
            }
            b'\'' => {
                self.pos += 1;
                let mut val = String::new();
                while self.pos < self.bytes.len() {
                    if self.bytes[self.pos] == b'\'' {
                        if self.pos + 1 < self.bytes.len() && self.bytes[self.pos + 1] == b'\'' {
                            val.push('\'');
                            self.pos += 2;
                            continue;
                        }
                        self.pos += 1;
                        break;
                    }
                    let ch = self.src[self.pos..].chars().next()?;
                    val.push(ch);
                    self.pos += ch.len_utf8();
                }
                Some(StepVal::Str(val))
            }
            b'(' => {
                let items = self.parse_arg_list()?;
                Some(StepVal::List(items))
            }
            b'.' => {
                // Distinguish float starting with '.' (e.g. `.5`) from enum `.T.` / `.MILLI.`
                if self.pos + 1 < self.bytes.len() && self.bytes[self.pos + 1].is_ascii_digit() {
                    self.parse_number()
                } else {
                    self.pos += 1;
                    let start = self.pos;
                    while self.pos < self.bytes.len() && self.bytes[self.pos] != b'.' {
                        self.pos += 1;
                    }
                    let name = self.src[start..self.pos].trim().to_ascii_uppercase();
                    if self.pos < self.bytes.len() && self.bytes[self.pos] == b'.' {
                        self.pos += 1;
                    }
                    Some(StepVal::Enum(name))
                }
            }
            b'+' | b'-' | b'0'..=b'9' => self.parse_number(),
            b'A'..=b'Z' | b'a'..=b'z' | b'_' => {
                let ident = self.parse_ident()?;
                self.skip_ws();
                if self.peek() == Some(b'(') {
                    let args = self.parse_arg_list()?;
                    Some(StepVal::Typed(args))
                } else {
                    Some(StepVal::Enum(ident))
                }
            }
            _ => None,
        }
    }

    fn parse_number(&mut self) -> Option<StepVal> {
        let start = self.pos;
        let mut is_float = false;
        if matches!(self.peek(), Some(b'+' | b'-')) {
            self.pos += 1;
        }
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
            self.pos += 1;
        }
        if self.peek() == Some(b'.') {
            is_float = true;
            self.pos += 1;
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            is_float = true;
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        let tok = &self.src[start..self.pos];
        if !is_float && let Ok(i) = tok.parse::<i64>() {
            return Some(StepVal::Int(i));
        }
        let f: f64 = tok.parse().ok()?;
        Some(StepVal::Float(f))
    }
}

fn find_section_case_insensitive(text: &str, keyword: &str, start_from: usize) -> Option<usize> {
    let bytes = text.as_bytes();
    let kw = keyword.as_bytes();
    if bytes.len() < kw.len() + start_from {
        return None;
    }
    let mut in_str = false;
    let mut i = start_from;
    while i + kw.len() <= bytes.len() {
        if bytes[i] == b'\'' {
            if in_str && i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                i += 2;
                continue;
            }
            in_str = !in_str;
            i += 1;
            continue;
        }
        if !in_str
            && bytes[i..i + kw.len()].eq_ignore_ascii_case(kw)
            && (i == 0 || !(bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_'))
        {
            return Some(i);
        }
        i += 1;
    }
    None
}

pub(super) fn parse_step_entities(
    raw: &str,
) -> Result<(HashMap<usize, StepEntity>, Vec<usize>), String> {
    let cleaned = strip_step_comments(raw);
    let data_pos = find_section_case_insensitive(&cleaned, "DATA;", 0)
        .ok_or_else(|| "STEP file missing DATA; section".to_string())?;
    let data_start = data_pos + 5;
    let data_end =
        find_section_case_insensitive(&cleaned, "ENDSEC;", data_start).unwrap_or(cleaned.len());
    let data_sec = &cleaned[data_start..data_end];

    let mut entities: HashMap<usize, StepEntity> = HashMap::new();
    let mut ordered_ids: Vec<usize> = Vec::new();

    for stmt in split_step_statements(data_sec) {
        let s = stmt.trim();
        let Some(rest) = s.strip_prefix('#') else {
            continue;
        };
        let Some(eq_idx) = rest.find('=') else {
            continue;
        };
        let Ok(id) = rest[..eq_idx].trim().parse::<usize>() else {
            continue;
        };
        let rhs = rest[eq_idx + 1..].trim();
        let mut parser = StepParser::new(rhs);
        if let Some(ent) = parser.parse_entity() {
            if !entities.contains_key(&id) {
                ordered_ids.push(id);
            }
            entities.insert(id, ent);
        }
    }

    ordered_ids.sort_unstable();
    Ok((entities, ordered_ids))
}
