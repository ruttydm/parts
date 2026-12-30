//! Planar linework in millimetres, exported as DXF R12.
#![forbid(unsafe_code)]
use std::fmt::Write;
pub(super) type Point = [f64; 2];
pub(super) type Line = [Point; 2];

pub(super) fn edges(path: &[Point]) -> impl Iterator<Item = Line> + '_ {
    path.iter()
        .zip(path.iter().cycle().skip(1))
        .map(|(&a, &b)| [a, b])
}

pub(super) fn area(path: &[Point]) -> f64 {
    edges(path)
        .map(|[[x, y], [u, v]]| x * v - y * u)
        .sum::<f64>()
        .abs()
        * 0.5
}

fn cross([a, b]: Line, c: Point) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn intersects(ab: Line, cd: Line) -> bool {
    let [a, b] = ab;
    let [c, d] = cd;
    (0..2).all(|k| a[k].min(b[k]) <= c[k].max(d[k]) && c[k].min(d[k]) <= a[k].max(b[k]))
        && cross(ab, c) * cross(ab, d) <= 0.
        && cross(cd, a) * cross(cd, b) <= 0.
}

pub(super) fn simple(path: &[Point]) -> bool {
    path.len() >= 3
        && area(path) > 0.
        && edges(path).enumerate().all(|(i, ab)| {
            ab[0] != ab[1]
                && !edges(path)
                    .enumerate()
                    .skip(i + 2)
                    .any(|(j, cd)| !(i == 0 && j + 1 == path.len()) && intersects(ab, cd))
        })
}

pub(super) fn disjoint(a: &[Point], b: &[Point]) -> bool {
    !edges(a).any(|ab| edges(b).any(|cd| intersects(ab, cd)))
}

pub(super) fn dxf(layers: &[(&str, Vec<Line>)]) -> String {
    let mut out = String::from(
        "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n1\n0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0\n0\nENDTAB\n0\nTABLE\n2\nLAYER\n",
    );
    writeln!(out, "70\n{}", layers.len() + 1).unwrap();
    for (n, name) in std::iter::once("0")
        .chain(layers.iter().map(|l| l.0))
        .enumerate()
    {
        let color = [7, 1, 5, 3][n];
        writeln!(
            out,
            "0\nLAYER\n2\n{name}\n70\n0\n62\n{color}\n6\nCONTINUOUS"
        )
        .unwrap();
    }
    out.push_str("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");
    for (name, lines) in layers {
        for [[x, y], [u, v]] in lines {
            writeln!(
                out,
                "0\nLINE\n8\n{name}\n10\n{x:.6}\n20\n{y:.6}\n30\n0\n11\n{u:.6}\n21\n{v:.6}\n31\n0"
            )
            .unwrap();
        }
    }
    out.push_str("0\nENDSEC\n0\nEOF\n");
    out
}
