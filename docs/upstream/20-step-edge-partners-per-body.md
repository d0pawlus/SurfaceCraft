# Draft 20: the STEP reader indexes every EDGE_CURVE of the file once per body, so reading a file of many bodies is quadratic

Status: filed 2026-12-01 as tangency-labs/solidcraft#24781 (Bug report, label `bug`), with the owner's approval. Confirmed by measurement on the pin `c02c5c51c` (kernel-only reproduction below, run through
`solidcore_step::p21::parse` + `topology::read_solids`, `ci` profile of this workspace, Apple silicon, the machine shared with other
builds); the code path was read first (2026-11-25). The same code is in tangency-labs/solidcraft `main` `652346795` (2026-11-30),
`solidcore/crates/solidcore-step/src/topology.rs`, `Builder::edge_between` (read there, not run: our pin is older).
The text is for the Bug report template of tangency-labs/solidcraft (kernel work goes into `solidcore/` of that repository, not the
read-only mirror).

**Duplicate search** (tangency-labs/solidcraft, read-only `gh search issues`, 2026-12-01): "edge_partners", "STEP import slow many
bodies", "solidcore-step edge_between": nothing.

## What happened

`solidcore_step::topology::read_solids` reads each solid item with a `Builder` of its own (`read_at`, `Builder::new`). When two
distinct VERTEX_POINTs of a body coincide within their tolerances, `Builder::meet` calls `Builder::edge_between`, and the first such
call of a builder fills its `edge_partners` map by walking every entity of the file (`self.ex.entities.values()`, keeping the ends of
every EDGE_CURVE). The map lives in the builder, so the next body walks the whole file again: a file of `B` bodies with coincident
vertices and `N` entities costs `B x N` steps, and since `N` grows with `B` it is quadratic in the bodies.

`meet(a, b)` is reached from `Builder::bound` for each pair of consecutive uses of an EDGE_LOOP (and last to first), and is cheap when
the two ends are one vertex (`find(a) == find(b)`). It reaches `edge_between` only when they are two different VERTEX_POINT entities
whose points coincide (`vertex_meet::points_meet` accepts them). A file writes a corner that way when every EDGE_CURVE has VERTEX_POINTs
of its own.

## Measured

Synthetic boxes (six planes, twelve EDGE_CURVEs, each edge with its own two VERTEX_POINTs, so three coincident VERTEX_POINTs at each
corner; about 147 entities and 5.6 kB a body) written in memory. `read_solids` only (the parse is not in the times). The control is
the same boxes with one VERTEX_POINT per corner (no coincident vertices: `meet` never reaches `edge_between`).

| bodies | entities | coincident vertices | x previous | control (shared vertices) | x previous |
|---|---|---|---|---|---|
| 250 | 36 750 | 0.247 s | | 0.089 s | |
| 500 | 73 500 | 0.861 s | x3.49 | 0.180 s | x2.02 |
| 1 000 | 147 000 | 3.881 s | x4.51 | 0.360 s | x2.01 |
| 2 000 | 294 000 | 17.722 s | x4.57 | 0.724 s | x2.01 |

Doubling the bodies multiplies the time by 4.5 with coincident vertices (quadratic: 4) and by 2.0 for the control (linear: 2). A second
run of 500 against 2 000 bodies gave 0.900 s and 15.327 s (x17.0; linear would be x4).

Fixed 250 bodies, the file padded with unrelated CARTESIAN_POINTs (each body's first join walks all of them):

| padding entities | coincident vertices | control |
|---|---|---|
| 0 | 0.245 s | 0.097 s |
| 250 000 | 0.631 s | 0.106 s |
| 500 000 | 0.961 s | 0.122 s |
| 1 000 000 | 1.712 s | 0.153 s |

The coincident case grows by about 1.5 s per million entities of padding with 250 bodies (6 ns per entity and body); the control by
0.06 s.

Through SurfaceCraft's own `step::import_report` (parse, the pre-read control-point estimate, `read_solids_with`, the record checks)
the same files take 0.948 s at 500 bodies and 3.514 s at 1 000: the application's pre-read estimate bounds the control points the
faces would hold, not this time, and the 256 MB size cap does not stop it either. Extrapolating the x4.5 per doubling (not measured):
about 45 000 boxes fill 256 MB and would take roughly 2 hours; the reader's own `MAX_SOLIDS` (100 000 solids, 14.7 million
entities at this size) roughly 11 hours, for a file the parser takes in seconds.

## Steps to reproduce (solidcore alone)

Copy the file below to `solidcore/crates/solidcore-step/tests/edge_partners_per_body.rs` and run
`cargo test --profile ci -p solidcore-step --test edge_partners_per_body -- --ignored --nocapture` (or drop the `#[ignore]`). It
prints the table above and fails `read_solids_time_is_close_to_linear_in_the_body_count`; the same code lives in the SurfaceCraft
repository as `docs/upstream/repro/solidcore_step_edge_partners.rs`.

```rust
//! Kernel-only reproduction for upstream draft 20 (`docs/upstream/20-step-edge-partners-per-body.md`).
//! Copy to `solidcore/crates/solidcore-step/tests/edge_partners_per_body.rs` of a solidcraft checkout and run:
//!   cargo test --profile ci -p solidcore-step --test edge_partners_per_body -- --ignored --nocapture
//!
//! Synthetic input only, written in memory: `bodies` boxes, each a MANIFOLD_SOLID_BREP of six planes whose twelve
//! EDGE_CURVEs each have two VERTEX_POINTs of their own, so that at every corner three distinct VERTEX_POINTs sit at one
//! point (a file may write a corner that way). The control writes the same boxes with one VERTEX_POINT per corner.
//! Expected: `read_solids` takes time linear in the size of the file. Seen on the pin `c02c5c51c`: about x4.5 per
//! doubling of the bodies with coincident vertices (x2.0 for the control).
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::indexing_slicing)] // test code

use std::fmt::Write as _;
use std::time::Instant;
const HEADER: &str = "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('x','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n";

/// The corner loops of a unit box's six faces, outward normals, counter-clockwise from outside.
/// A corner is `x + 2 y + 4 z`.
const FACES: [([usize; 4], [f64; 3]); 6] = [
    ([0, 2, 3, 1], [0.0, 0.0, -1.0]),
    ([4, 5, 7, 6], [0.0, 0.0, 1.0]),
    ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
    ([3, 2, 6, 7], [0.0, 1.0, 0.0]),
    ([2, 0, 4, 6], [-1.0, 0.0, 0.0]),
    ([1, 3, 7, 5], [1.0, 0.0, 0.0]),
];

fn corner(c: usize, shift: f64) -> [f64; 3] {
    [shift + (c & 1) as f64, ((c >> 1) & 1) as f64, ((c >> 2) & 1) as f64]
}

/// One STEP text of `bodies` boxes 3 mm apart, with `padding` unrelated CARTESIAN_POINTs after
/// them. With `own_vertices` every EDGE_CURVE has two VERTEX_POINTs of its own (three coincident
/// ones per corner); without, one VERTEX_POINT per corner.
fn boxes(bodies: usize, own_vertices: bool, padding: usize) -> String {
    let mut s = String::from(HEADER);
    let mut id = 0usize;
    let mut next = || {
        id += 1;
        id
    };
    for b in 0..bodies {
        let shift = 3.0 * b as f64;
        let corners: Vec<usize> = (0..8).map(|_| next()).collect();
        for (c, &i) in corners.iter().enumerate() {
            let p = corner(c, shift);
            writeln!(s, "#{i}=CARTESIAN_POINT('',({:.1},{:.1},{:.1}));", p[0], p[1], p[2]).unwrap();
        }
        let dirs: Vec<usize> = (0..3).map(|_| next()).collect();
        for (k, &i) in dirs.iter().enumerate() {
            let d = [(k == 0) as u8, (k == 1) as u8, (k == 2) as u8];
            writeln!(s, "#{i}=DIRECTION('',({}.,{}.,{}.));", d[0], d[1], d[2]).unwrap();
        }
        // one VERTEX_POINT per corner, used when the vertices are shared
        let shared: Vec<usize> = (0..8).map(|_| next()).collect();
        for (c, &v) in shared.iter().enumerate() {
            writeln!(s, "#{v}=VERTEX_POINT('',#{});", corners[c]).unwrap();
        }
        // the twelve edges: (low corner, high corner) -> EDGE_CURVE
        let mut edges: Vec<((usize, usize), usize)> = Vec::new();
        for (loop_corners, _) in FACES {
            for k in 0..4 {
                let (p, q) = (loop_corners[k], loop_corners[(k + 1) % 4]);
                let key = (p.min(q), p.max(q));
                if edges.iter().any(|(e, _)| *e == key) {
                    continue;
                }
                let axis = (key.1 ^ key.0).trailing_zeros() as usize;
                let (vs, ve) = if own_vertices {
                    let (vs, ve) = (next(), next());
                    writeln!(
                        s,
                        "#{vs}=VERTEX_POINT('',#{});\n#{ve}=VERTEX_POINT('',#{});",
                        corners[key.0], corners[key.1]
                    )
                    .unwrap();
                    (vs, ve)
                } else {
                    (shared[key.0], shared[key.1])
                };
                let (vec, line, edge) = (next(), next(), next());
                writeln!(s, "#{vec}=VECTOR('',#{},1.);", dirs[axis]).unwrap();
                writeln!(s, "#{line}=LINE('',#{},#{vec});", corners[key.0]).unwrap();
                writeln!(s, "#{edge}=EDGE_CURVE('',#{vs},#{ve},#{line},.T.);").unwrap();
                edges.push((key, edge));
            }
        }
        let mut faces = Vec::new();
        for (loop_corners, normal) in FACES {
            let mut uses = Vec::new();
            for k in 0..4 {
                let (p, q) = (loop_corners[k], loop_corners[(k + 1) % 4]);
                let edge = edges.iter().find(|(e, _)| *e == (p.min(q), p.max(q))).unwrap().1;
                let oe = next();
                writeln!(s, "#{oe}=ORIENTED_EDGE('',*,*,#{edge},{});", if p < q { ".T." } else { ".F." }).unwrap();
                uses.push(oe);
            }
            let list = uses.iter().map(|u| format!("#{u}")).collect::<Vec<_>>().join(",");
            let (lp, bound, nd, rd, frame, plane, face) = (next(), next(), next(), next(), next(), next(), next());
            let origin = corners[loop_corners[0]];
            let reference = if normal[2] == 0.0 { "0.,0.,1." } else { "1.,0.,0." };
            writeln!(s, "#{lp}=EDGE_LOOP('',({list}));\n#{bound}=FACE_OUTER_BOUND('',#{lp},.T.);").unwrap();
            writeln!(
                s,
                "#{nd}=DIRECTION('',({:.0}.,{:.0}.,{:.0}.));\n#{rd}=DIRECTION('',({reference}));",
                normal[0], normal[1], normal[2]
            )
            .unwrap();
            writeln!(s, "#{frame}=AXIS2_PLACEMENT_3D('',#{origin},#{nd},#{rd});\n#{plane}=PLANE('',#{frame});")
                .unwrap();
            let face_id = face;
            writeln!(s, "#{face_id}=ADVANCED_FACE('',(#{bound}),#{plane},.T.);").unwrap();
            faces.push(face_id);
        }
        let (shell, solid) = (next(), next());
        let list = faces.iter().map(|f| format!("#{f}")).collect::<Vec<_>>().join(",");
        writeln!(s, "#{shell}=CLOSED_SHELL('',({list}));\n#{solid}=MANIFOLD_SOLID_BREP('',#{shell});").unwrap();
    }
    for _ in 0..padding {
        let i = next();
        writeln!(s, "#{i}=CARTESIAN_POINT('',(0.,0.,0.));").unwrap();
    }
    s.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    s
}

/// Parses `text` and reads its solids with solidcore alone; returns (bodies read, entities,
/// seconds of `read_solids`).
fn solidcore_read(text: &str) -> (usize, usize, f64) {
    let exchange = solidcore_step::p21::parse(text).unwrap();
    let t = Instant::now();
    let read = solidcore_step::topology::read_solids(&exchange);
    let secs = t.elapsed().as_secs_f64();
    assert!(read.failures.is_empty(), "refused: {:?}", read.failures.first());
    (read.solids.len(), exchange.entities.len(), secs)
}

fn series(label: &str, own_vertices: bool, padding: usize, counts: &[usize]) {
    let mut previous: Option<f64> = None;
    for &n in counts {
        let text = boxes(n, own_vertices, padding);
        let (read, entities, secs) = solidcore_read(&text);
        assert_eq!(read, n);
        let ratio = previous.map_or(String::from("-"), |p| format!("x{:.2}", secs / p));
        eprintln!(
            "{label}: bodies {n:5}  entities {entities:8}  bytes {:9}  read_solids {secs:8.3} s  vs previous {ratio}",
            text.len()
        );
        previous = Some(secs);
    }
}

/// Bodies double: quadratic reads as x4 per row, linear as x2.
#[test]
#[ignore = "measurement"]
fn read_solids_time_by_body_count() {
    let counts = [250, 500, 1000, 2000];
    series("coincident vertices", true, 0, &counts);
    series("control, shared vertices", false, 0, &counts);
}

/// Four times the bodies must not take much more than four times as long (linear: x4; seen on the
/// pin: x17 to x21 with coincident vertices, x4 for the control).
#[test]
#[ignore = "fails on the pin: read_solids is quadratic in the bodies of the file"]
fn read_solids_time_is_close_to_linear_in_the_body_count() {
    let time = |bodies: usize| solidcore_read(&boxes(bodies, true, 0)).2;
    let (small, large) = (time(500), time(2000));
    assert!(large <= 8.0 * small, "500 bodies {small:.3} s, 2000 bodies {large:.3} s: x{:.1}", large / small);
}
```

## Expected

Reading a file takes time linear in its size, with or without coincident vertices: 2 000 bodies about four times the time of 500.

## Suggested fix

Build the partner index once per file, not once per body: fill the map from the EDGE_CURVEs in `Index::new` (or in the `Reader` shared by
the builders of one context, or lazily once in a `OnceCell` held by `read_solids_in` and passed to each `Builder`), and let every
`Builder::edge_between` only look pairs up in it. One walk of the file then serves all bodies: `N` plus the lookups.

Note for `main`: there the walk also skips an EDGE_CURVE whose two ends are at one point (`!self.at_one_point(a, z)`), which reads
the builder's vertices and so differs per body. The shared index should hold every EDGE_CURVE with two different ends, and the
`at_one_point` test moves to the lookup (the `ends` loop of `edge_between`), where the builder already filters by its own
`vertex_ids`.

Not measured: the release profile, files with fewer EDGE_CURVEs per body, or other readers in the crate (`read_faces_with` builds a
`Builder` per face, a possible second place of the same shape; read, not run).

## Version

solidcore `c02c5c51c` (tangency-labs/solidcore, as pinned by SurfaceCraft 0.3.0); the same code in tangency-labs/solidcraft `main`
`652346795`. macOS (Apple silicon), Rust 1.99.1, `ci` profile of the SurfaceCraft workspace (`opt-level = 2`).

## In SurfaceCraft

No workaround: the reader is reached through `solidcore_step::topology::read_solids_with` (`crates/kernel/src/step.rs`,
`import_report`). The measurement is `crates/kernel/tests/step_edge_partners.rs` (`#[ignore]`: it never runs in CI).
