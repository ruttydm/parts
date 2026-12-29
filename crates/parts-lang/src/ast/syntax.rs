//! Scan logical statements and split nested expressions without breaking quoted text or selectors.

/// Strip `#` or `//` comments outside quotes while preserving split-face selectors like `plate.top#0`.
pub fn strip_line_comment(line: &str) -> &str {
    let bytes = line.as_bytes();
    let mut in_quotes = false;
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_quotes = !in_quotes;
        } else if !in_quotes {
            if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'/' {
                return &line[..i];
            }
            if b == b'#' {
                let prev_is_ident = i > 0
                    && (bytes[i - 1].is_ascii_alphanumeric()
                        || bytes[i - 1] == b'_'
                        || bytes[i - 1] == b']');
                if !prev_is_ident {
                    return &line[..i];
                }
            }
        }
        i += 1;
    }
    line
}

#[derive(Debug, Clone)]
pub(super) struct StmtSpan {
    pub(super) text: String,
    pub(super) line: usize,
}

/// Split source or block text into logical statements separated by `;` or newlines,
/// keeping `{ ... }`, `(...)`, `[...]` balanced and joining continuation lines starting with `|>`.
pub(super) fn split_statements(source: &str, start_line: usize) -> Result<Vec<StmtSpan>, String> {
    let mut raw_stmts: Vec<StmtSpan> = Vec::new();
    let mut cur = String::new();
    let mut cur_line = start_line;
    let mut brace_depth = 0i32;
    let mut paren_depth = 0i32;
    let mut bracket_depth = 0i32;
    let mut in_quotes = false;

    for (offset, raw_line) in source.lines().enumerate() {
        let line_no = start_line + offset;
        let clean = strip_line_comment(raw_line);
        let trimmed = clean.trim();
        if trimmed.is_empty() && brace_depth == 0 && paren_depth == 0 && bracket_depth == 0 {
            if !cur.trim().is_empty() {
                raw_stmts.push(StmtSpan {
                    text: cur.trim().to_string(),
                    line: cur_line,
                });
                cur.clear();
            }
            continue;
        }

        // A leading pipeline operator continues the previous statement.
        if brace_depth == 0
            && paren_depth == 0
            && bracket_depth == 0
            && cur.trim().is_empty()
            && trimmed.starts_with("|>")
            && let Some(prev) = raw_stmts.last_mut()
        {
            prev.text.push(' ');
            prev.text.push_str(trimmed);
            continue;
        }

        let chars: Vec<char> = clean.chars().collect();
        let mut i = 0;
        while i < chars.len() {
            let ch = chars[i];
            if ch == '"' && (i == 0 || chars[i - 1] != '\\') {
                in_quotes = !in_quotes;
                if cur.trim().is_empty() {
                    cur_line = line_no;
                }
                cur.push(ch);
                i += 1;
                continue;
            }
            if !in_quotes {
                match ch {
                    '{' => brace_depth += 1,
                    '}' => {
                        brace_depth -= 1;
                        if brace_depth < 0 {
                            return Err(format!("line {line_no}: unexpected closing `}}`"));
                        }
                    }
                    '(' => paren_depth += 1,
                    ')' => {
                        paren_depth -= 1;
                        if paren_depth < 0 {
                            return Err(format!("line {line_no}: unexpected closing `)`"));
                        }
                    }
                    '[' => bracket_depth += 1,
                    ']' => {
                        bracket_depth -= 1;
                        if bracket_depth < 0 {
                            return Err(format!("line {line_no}: unexpected closing `]`"));
                        }
                    }
                    ';' if brace_depth == 0 && paren_depth == 0 && bracket_depth == 0 => {
                        if !cur.trim().is_empty() {
                            raw_stmts.push(StmtSpan {
                                text: cur.trim().to_string(),
                                line: cur_line,
                            });
                            cur.clear();
                        }
                        i += 1;
                        continue;
                    }
                    _ => {}
                }
            }
            if cur.trim().is_empty() && !ch.is_whitespace() {
                cur_line = line_no;
            }
            cur.push(ch);
            if !in_quotes && ch == '}' && brace_depth == 0 && paren_depth == 0 && bracket_depth == 0
            {
                raw_stmts.push(StmtSpan {
                    text: cur.trim().to_string(),
                    line: cur_line,
                });
                cur.clear();
            }
            i += 1;
        }

        if brace_depth == 0 && paren_depth == 0 && bracket_depth == 0 {
            if !cur.trim().is_empty() {
                raw_stmts.push(StmtSpan {
                    text: cur.trim().to_string(),
                    line: cur_line,
                });
                cur.clear();
            }
        } else {
            cur.push('\n');
        }
    }

    if brace_depth != 0 || paren_depth != 0 || bracket_depth != 0 {
        return Err(format!(
            "line {cur_line}: unclosed delimiter in statement starting here"
        ));
    }
    if !cur.trim().is_empty() {
        raw_stmts.push(StmtSpan {
            text: cur.trim().to_string(),
            line: cur_line,
        });
    }

    Ok(raw_stmts)
}

pub fn parse_quoted_or_raw(s: &str) -> String {
    let t = s.trim();
    if t.starts_with('"') && t.ends_with('"') && t.len() >= 2 {
        t[1..t.len() - 1].to_string()
    } else {
        t.to_string()
    }
}

pub fn extract_trailing_label(s: &str) -> (&str, Option<String>) {
    let t = s.trim_end();
    if let Some(stripped) = t.strip_suffix('"')
        && let Some(open) = stripped.rfind('"')
    {
        let label = stripped[open + 1..].to_string();
        let before = stripped[..open].trim_end();
        return (before, Some(label));
    }
    (t, None)
}

pub(super) fn split_assign<'a>(
    s: &'a str,
    line: usize,
    kw: &str,
) -> Result<(&'a str, &'a str), String> {
    split_top_level_once(s, '=')
        .map(|(l, r)| (l.trim(), r.trim()))
        .ok_or_else(|| format!("line {line}: expected `=` in `{kw}` declaration"))
}

pub(super) fn is_ident(s: &str) -> bool {
    !s.is_empty()
        && s.bytes().enumerate().all(|(i, b)| {
            if i == 0 {
                b.is_ascii_alphabetic() || b == b'_'
            } else {
                b.is_ascii_alphanumeric() || b == b'_'
            }
        })
}

pub(super) fn strip_call<'a>(s: &'a str, fn_name: &str) -> Option<&'a str> {
    let t = s.trim();
    let rest = t.strip_prefix(fn_name)?;
    let rest = rest.trim_start();
    if !rest.starts_with('(') || !rest.ends_with(')') {
        return None;
    }
    // Verify the opening '(' matches the very last ')'
    let bytes = rest.as_bytes();
    let mut depth = 0i32;
    let mut in_q = false;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_q = !in_q;
        } else if !in_q {
            if b == b'(' {
                depth += 1;
            } else if b == b')' {
                depth -= 1;
                if depth == 0 && i + 1 < bytes.len() {
                    return None;
                }
            }
        }
    }
    if depth == 0 {
        Some(&rest[1..rest.len() - 1])
    } else {
        None
    }
}

pub(super) fn strip_outer_parens(s: &str) -> &str {
    let mut t = s.trim();
    loop {
        if !(t.starts_with('(') && t.ends_with(')')) {
            return t;
        }
        let bytes = t.as_bytes();
        let mut depth = 0i32;
        let mut in_q = false;
        let mut wraps_all = true;
        for (i, &b) in bytes.iter().enumerate() {
            if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
                in_q = !in_q;
            } else if !in_q {
                if b == b'(' {
                    depth += 1;
                } else if b == b')' {
                    depth -= 1;
                    if depth == 0 && i + 1 < bytes.len() {
                        wraps_all = false;
                        break;
                    }
                }
            }
        }
        if wraps_all && depth == 0 {
            t = t[1..t.len() - 1].trim();
        } else {
            return t;
        }
    }
}

pub(super) fn split_top_level_once(s: &str, needle: char) -> Option<(&str, &str)> {
    let mut p = 0i32;
    let mut b = 0i32;
    let mut c = 0i32;
    let mut in_q = false;
    let chars: Vec<(usize, char)> = s.char_indices().collect();
    for (idx, &(byte_i, ch)) in chars.iter().enumerate() {
        if ch == '"' && (idx == 0 || chars[idx - 1].1 != '\\') {
            in_q = !in_q;
            continue;
        }
        if !in_q {
            match ch {
                '(' => p += 1,
                ')' => p -= 1,
                '[' => b += 1,
                ']' => b -= 1,
                '{' => c += 1,
                '}' => c -= 1,
                _ => {}
            }
            if ch == needle && p == 0 && b == 0 && c == 0 {
                // Skip `==`, `>=`, `<=`, `!=`
                let prev = idx.checked_sub(1).map(|k| chars[k].1);
                let next = chars.get(idx + 1).map(|k| k.1);
                if needle == '='
                    && (matches!(prev, Some('!' | '<' | '>' | '=')) || next == Some('='))
                {
                    continue;
                }
                return Some((&s[..byte_i], &s[byte_i + ch.len_utf8()..]));
            }
        }
    }
    None
}

pub(super) fn split_top_level_pipes(s: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let mut p = 0i32;
    let mut b = 0i32;
    let mut c = 0i32;
    let mut in_q = false;
    let mut start = 0usize;
    let mut i = 0usize;
    while i < bytes.len() {
        let ch = bytes[i];
        if ch == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_q = !in_q;
            i += 1;
            continue;
        }
        if !in_q {
            match ch {
                b'(' => p += 1,
                b')' => p -= 1,
                b'[' => b += 1,
                b']' => b -= 1,
                b'{' => c += 1,
                b'}' => c -= 1,
                b'|' if p == 0
                    && b == 0
                    && c == 0
                    && i + 1 < bytes.len()
                    && bytes[i + 1] == b'>' =>
                {
                    out.push(s[start..i].trim());
                    i += 2;
                    start = i;
                    continue;
                }
                _ => {}
            }
        }
        i += 1;
    }
    out.push(s[start..].trim());
    out
}

pub(super) fn split_last_top_level_binop<'a>(
    s: &'a str,
    ops: &[char],
) -> Option<(&'a str, char, &'a str)> {
    let mut p = 0i32;
    let mut b = 0i32;
    let mut c = 0i32;
    let mut in_q = false;
    let mut last: Option<(usize, char)> = None;
    let chars: Vec<(usize, char)> = s.char_indices().collect();
    for (idx, &(byte_i, ch)) in chars.iter().enumerate() {
        if ch == '"' && (idx == 0 || chars[idx - 1].1 != '\\') {
            in_q = !in_q;
            continue;
        }
        if !in_q {
            match ch {
                '(' => p += 1,
                ')' => p -= 1,
                '[' => b += 1,
                ']' => b -= 1,
                '{' => c += 1,
                '}' => c -= 1,
                _ if p == 0 && b == 0 && c == 0 && ops.contains(&ch) => {
                    // Require non-empty LHS so leading unary `-` is not mistaken for binary `-`
                    if !s[..byte_i].trim().is_empty() {
                        last = Some((byte_i, ch));
                    }
                }
                _ => {}
            }
        }
    }
    last.map(|(bi, op)| (s[..bi].trim(), op, s[bi + op.len_utf8()..].trim()))
}

pub(super) fn split_args(s: &str, line: usize) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut p = 0i32;
    let mut b = 0i32;
    let mut c = 0i32;
    let mut in_q = false;
    let chars: Vec<char> = s.chars().collect();
    for (i, &ch) in chars.iter().enumerate() {
        if ch == '"' && (i == 0 || chars[i - 1] != '\\') {
            in_q = !in_q;
            cur.push(ch);
            continue;
        }
        if !in_q {
            match ch {
                '(' => p += 1,
                ')' => p -= 1,
                '[' => b += 1,
                ']' => b -= 1,
                '{' => c += 1,
                '}' => c -= 1,
                ',' if p == 0 && b == 0 && c == 0 => {
                    out.push(cur.trim().to_string());
                    cur.clear();
                    continue;
                }
                _ => {}
            }
        }
        cur.push(ch);
    }
    if p != 0 || b != 0 || c != 0 {
        return Err(format!(
            "line {line}: unbalanced delimiters in argument list `{s}`"
        ));
    }
    if !cur.trim().is_empty() {
        out.push(cur.trim().to_string());
    }
    Ok(out)
}

pub(super) fn split_kw(arg: &str) -> Option<(&str, &str)> {
    let (k, v) = split_top_level_once(arg, ':')?;
    let k = k.trim();
    if is_ident(k) {
        Some((k, v.trim()))
    } else {
        None
    }
}

pub(super) fn strip_kw(arg: &str) -> String {
    if let Some((_, v)) = split_kw(arg) {
        v.to_string()
    } else {
        arg.trim().to_string()
    }
}

pub(super) fn extract_leading_parens<'a>(
    s: &'a str,
    line: usize,
    ctx: &str,
) -> Result<(&'a str, &'a str), String> {
    let t = s.trim();
    if !t.starts_with('(') {
        return Err(format!(
            "line {line}: expected `(...)` in `{ctx}`, found `{t}`"
        ));
    }
    let bytes = t.as_bytes();
    let mut depth = 0i32;
    let mut in_q = false;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_q = !in_q;
        } else if !in_q {
            if b == b'(' {
                depth += 1;
            } else if b == b')' {
                depth -= 1;
                if depth == 0 {
                    return Ok((&t[1..i], &t[i + 1..]));
                }
            }
        }
    }
    Err(format!("line {line}: unclosed `(` in `{ctx}`"))
}

pub(super) fn parse_vec2_tuple(
    s: &str,
    line: usize,
    ctx: &str,
) -> Result<(String, String), String> {
    let inner = strip_outer_parens(s.trim());
    let args = split_args(inner, line)?;
    if args.len() != 2 {
        return Err(format!(
            "line {line}: expected 2D tuple `(x, y)` in `{ctx}`, got `{s}`"
        ));
    }
    Ok((args[0].clone(), args[1].clone()))
}

pub(super) fn parse_vec3_tuple(
    s: &str,
    line: usize,
    ctx: &str,
) -> Result<(String, String, String), String> {
    let inner = strip_outer_parens(s.trim());
    let args = split_args(inner, line)?;
    if args.len() != 3 {
        return Err(format!(
            "line {line}: expected 3D tuple `(x, y, z)` in `{ctx}`, got `{s}`"
        ));
    }
    Ok((args[0].clone(), args[1].clone(), args[2].clone()))
}

pub(super) fn parse_point2_list(
    s: &str,
    line: usize,
    ctx: &str,
) -> Result<Vec<(String, String)>, String> {
    let t = s.trim();
    let inner = t
        .strip_prefix('[')
        .and_then(|x| x.strip_suffix(']'))
        .ok_or_else(|| format!("line {line}: expected `[(x, y), ...]` list in `{ctx}`"))?;
    let items = split_args(inner, line)?;
    let mut out = Vec::with_capacity(items.len());
    for it in items {
        out.push(parse_vec2_tuple(&it, line, ctx)?);
    }
    Ok(out)
}
