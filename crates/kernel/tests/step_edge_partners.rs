//! Measurement for upstream draft 20 (`docs/upstream/20-step-edge-partners-per-body.md`): does
//! `solidcore_step::topology` index every EDGE_CURVE of the file once per body?
//!
//! Synthetic input only, written in memory: `bodies` boxes, each a MANIFOLD_SOLID_BREP of six
//! planes whose twelve EDGE_CURVEs each have two VERTEX_POINTs of their own, so that at every
//! corner three distinct VERTEX_POINTs sit at one point (the "coincident vertices" a file may
//! write). The control writes the same boxes with one VERTEX_POINT per corner. Both tests are
//! `#[ignore]`: measurements, never run by CI.
//!   cargo test --profile ci -p surfacecraft-kernel --test step_edge_partners -- --ignored --nocapture
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::indexing_slicing)] // test code

use std::fmt::Write as _;
use std::time::Instant;
use surfacecraft_kernel::step;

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

/// A fixed number of bodies in a file padded with unrelated entities: each doubling of the padding
/// doubles the entities every body's first join walks.
#[test]
#[ignore = "measurement"]
fn read_solids_time_by_padding() {
    for (label, own) in [("coincident vertices", true), ("control, shared vertices", false)] {
        let mut previous: Option<f64> = None;
        for padding in [0, 250_000, 500_000, 1_000_000] {
            let text = boxes(250, own, padding);
            let (read, entities, secs) = solidcore_read(&text);
            assert_eq!(read, 250);
            let ratio = previous.map_or(String::from("-"), |p| format!("x{:.2}", secs / p));
            eprintln!(
                "{label}: 250 bodies, padding {padding:8}  entities {entities:8}  read_solids {secs:8.3} s  vs previous {ratio}"
            );
            previous = Some(secs);
        }
    }
}

/// The application's own path: `import.step`'s function on the same files. Its pre-read estimate
/// bounds control points, not this time.
#[test]
#[ignore = "measurement"]
fn import_time_by_body_count() {
    for n in [500, 1000] {
        let text = boxes(n, true, 0);
        let t = Instant::now();
        let imported = step::import_report(text.as_bytes()).unwrap();
        eprintln!(
            "step::import_report: bodies {n:5}  read {}  refused {}  {:.3} s",
            imported.bodies.len(),
            imported.refused.len(),
            t.elapsed().as_secs_f64()
        );
        assert_eq!(imported.bodies.len(), n);
    }
}
