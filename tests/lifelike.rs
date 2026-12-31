//! Very light hair, on a head that lurches and once spins at once. Right recordings of it must agree every time.
mod common;
use common::{header, step_bytes, Recording, DT, G};
use smp_sim::check::{check, Report};
use smp_sim::system::*;
use smp_sim::trace::Trace;

type Q = [f32; 4];
fn qm(a: Q, b: Q) -> Q {
    let ([ax, ay, az, aw], [bx, by, bz, bw]) = (a, b);
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}
fn conj(q: Q) -> Q {
    [-q[0], -q[1], -q[2], q[3]]
}
fn rotv(q: Q, v: [f32; 3]) -> [f32; 3] {
    let r = qm(qm(q, [v[0], v[1], v[2], 0.0]), conj(q));
    [r[0], r[1], r[2]]
}
fn axis(a: [f32; 3], ang: f32) -> Q {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let s = (ang / 2.0).sin() / l;
    [a[0] * s, a[1] * s, a[2] * s, (ang / 2.0).cos()]
}
fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

struct Sys {
    bodies: Vec<Body>,
    local: Vec<Frame>, // in head space
    joints: Vec<Joint>,
    gravity: Vec<f32>,
}

fn fixed(
    frame_a: Frame,
    a: usize,
    b: usize,
    la: &[Frame],
    lo: [f32; 3],
    hi: [f32; 3],
    k: [f32; 3],
    d: [f32; 3],
) -> Joint {
    let mut j = Joint::new(a, b);
    j.frame_a = frame_a;
    let w = Frame {
        pos: add(la[a].pos, rotv(la[a].rot, frame_a.pos)),
        rot: qm(la[a].rot, frame_a.rot),
    };
    let back = conj(la[b].rot);
    let p = [
        w.pos[0] - la[b].pos[0],
        w.pos[1] - la[b].pos[1],
        w.pos[2] - la[b].pos[2],
    ];
    j.frame_b = Frame {
        pos: rotv(back, p),
        rot: qm(back, w.rot),
    };
    for i in 0..3 {
        j.axes[i] = Axis {
            lower: 0.0,
            upper: 0.0,
            ..Axis::default()
        };
        j.axes[i + 3] = Axis {
            lower: lo[i],
            upper: hi[i],
            stiffness: k[i],
            damping: d[i],
            ..Axis::default()
        };
    }
    j
}

fn head() -> Body {
    Body {
        kinematic: 1,
        inv_mass: 0.0,
        inv_inertia: [0.0; 3],
        ..Body::default()
    }
}

fn elf() -> Sys {
    let b = Body {
        inv_mass: 50.0,
        inv_inertia: [0.5, 1.0, 0.5],
        ..Body::default()
    };
    let mut local = vec![Frame::default()];
    for (p, r) in [
        ([0.0, 8.0, 9.0], 0.3),
        ([0.5, -7.0, 6.0], 2.7),
        ([-6.0, -3.0, 5.0], 1.6),
        ([6.0, -3.0, 5.0], -1.6),
    ] {
        local.push(Frame {
            pos: p,
            rot: qm(axis([0.0, 0.0, 1.0], r), axis([1.0, 0.2, 0.0], -1.4)),
        });
    }
    let fa = Frame {
        pos: [0.0, -5.0, 0.0],
        ..Frame::default()
    };
    let j = |i: usize, lz: f32, uz: f32| {
        fixed(
            fa,
            i,
            0,
            &local,
            [0.0, 0.0, lz],
            [0.5, 0.0, uz],
            [100.0, 1.0, 50.0],
            [10.0, 1.0, 10.0],
        )
    };
    let joints = vec![
        j(1, -1.0, 1.0),
        j(2, -1.0, 1.0),
        j(3, -1.0, 0.5),
        j(4, -0.5, 1.0),
    ];
    Sys {
        bodies: vec![head(), b, b, b, b],
        local,
        joints,
        gravity: vec![0.0; 5],
    }
}

/// strands of `n` bones each hanging on the head
fn chains(strands: usize, n: usize, mass: f32, inertia: f32, damp: f32, grav: f32) -> Sys {
    let b = Body {
        inv_mass: 1.0 / mass,
        inv_inertia: [1.0 / inertia; 3],
        linear_damping: damp,
        angular_damping: damp,
        ..Body::default()
    };
    let mut s = Sys {
        bodies: vec![head()],
        local: vec![Frame::default()],
        joints: vec![],
        gravity: vec![0.0],
    };
    for k in 0..strands {
        let t = k as f32 * std::f32::consts::TAU / strands as f32;
        let mut parent = 0;
        for i in 0..n {
            s.local.push(Frame {
                pos: [7.0 * t.cos(), 7.0 * t.sin(), 5.0 - 4.0 * i as f32],
                rot: qm(
                    axis([0.0, 0.0, 1.0], t),
                    axis([1.0, 0.0, 0.1], 3.0 + 0.1 * i as f32),
                ),
            });
            s.bodies.push(b);
            s.gravity.push(grav * mass);
            let me = s.local.len() - 1;
            s.joints.push(fixed(
                Frame::default(),
                me,
                parent,
                &s.local,
                [-0.2, -0.1, -0.1],
                [0.2, 0.5, 0.1],
                [1.0; 3],
                [0.0; 3],
            ));
            parent = me;
        }
    }
    s
}

struct How {
    steps: usize,
    shift: [f32; 3],
    dts: &'static [f32],
    speed: f32,
    seed: f32,
    jump: Option<usize>,
    free: usize, // bodies in the solver's world that the recording doesn't list (dynamic meshes)
}
impl Default for How {
    fn default() -> How {
        How {
            steps: 1650,
            shift: [0.0; 3],
            dts: &[DT],
            speed: 60.0,
            seed: 0.0,
            jump: Some(400),
            free: 0,
        }
    }
}

fn record(s: &Sys, solver: &Solver, h: &How) -> Recording {
    let start = qm(
        axis([0.0, 0.0, 1.0], 0.7 + h.seed),
        axis([1.0, 0.3, 0.0], 0.4),
    );
    let n = s.bodies.len();
    // free bodies first
    let mut all: Vec<Body> = vec![Body::default(); h.free];
    all.extend(&s.bodies);
    let joints: Vec<Joint> = s
        .joints
        .iter()
        .map(|j| Joint {
            a: j.a + h.free as i32,
            b: j.b + h.free as i32,
            ..*j
        })
        .collect();
    let mut w = World::new(solver, &all, &joints);
    for i in 0..n {
        let mut st = State::default();
        st.at.pos = add(h.shift, rotv(start, s.local[i].pos));
        st.at.rot = qm(start, s.local[i].rot);
        w.set_state(h.free + i, &st);
    }
    let names: Vec<String> = (0..n).map(|i| format!("B{i}")).collect();
    let names: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
    let mut out = vec![];
    let mut t = h.seed;
    let mut x = 0x9E37_79B9u32 ^ (h.seed * 1000.0) as u32;
    let mut rnd = || {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        (x as f32 / u32::MAX as f32) - 0.5
    };
    for k in 0..h.steps {
        let dt = h.dts[k % h.dts.len()];
        t += dt;
        // the head's own state is kept: only velocities are set, as the plugin does (set_state would round its basis)
        let mut now = w.state(h.free);
        let go = if (k / 200) % 2 == 0 { h.speed } else { 0.0 };
        now.lin = [
            go * (t * 1.3).cos() + rnd(),
            go * (t * 0.7).sin() + rnd(),
            8.0 * (t * 9.0).sin() * (go / 60.0) + rnd(),
        ];
        now.ang = [
            0.6 * (t * 5.0).sin(),
            0.4 * (t * 4.1).cos(),
            1.5 * (t * 0.9).sin(),
        ];
        if Some(k) == h.jump {
            now.ang = [0.0, 0.0, 188.0];
        }
        (now.ilin, now.iang) = (now.lin, now.ang);
        w.set_state(h.free, &now);
        for i in 1..n {
            w.set_force(h.free + i, [0.0, 0.0, G * s.gravity[i]], [0.0; 3]);
        }
        let pre: Vec<State> = (0..n).map(|i| w.state(h.free + i)).collect();
        w.step(dt);
        let post: Vec<State> = (0..n).map(|i| w.state(h.free + i)).collect();
        let mut b = step_bytes(k as u32, [0.0; 3], &s.bodies, &pre, &post, None, &[]);
        b[4..8].copy_from_slice(&dt.to_le_bytes());
        out.push(b);
    }
    Recording {
        head: header(&names, &s.bodies, &s.joints, solver, h.steps),
        steps: out,
    }
}

fn of(name: &str, r: &Recording) -> Report {
    check(&Trace::open(&r.write(name)).unwrap())
}

fn rounds(n: i32) -> Solver {
    Solver {
        iterations: n,
        ..Solver::default()
    }
}

/// At a joint's limit the last bit decides, and the recording doesn't hold it.
fn every_time(name: &'static str, s: Sys, runs: usize) {
    let s = std::sync::Arc::new(s);
    let all: Vec<_> = (0..4)
        .map(|part| {
            let s = s.clone();
            std::thread::spawn(move || {
                let mut flipped = 0;
                for k in (part..runs).step_by(4) {
                    let how = How {
                        shift: [12.0, -7.0, 60.0],
                        seed: k as f32 * 0.37 + 0.1,
                        ..How::default()
                    };
                    let r = of(&format!("{name}_{part}"), &record(&s, &rounds(32), &how));
                    assert!(r.passed, "{name} {k}: {r:#?}");
                    flipped += r.flipped;
                }
                flipped
            })
        })
        .collect();
    let flipped: usize = all.into_iter().map(|t| t.join().unwrap()).sum();
    println!("{name}: {flipped} after a nudge");
    assert!(
        flipped > 0,
        "{name} no longer meets a step where the last bit decides"
    );
}

#[test]
fn dark_elf_hair_agrees_every_time() {
    every_time("elf", elf(), 40);
}

#[test]
fn a_fringe_agrees_every_time() {
    every_time("fringe", chains(3, 2, 0.5, 10.0, 0.79, 1.0), 40);
}

#[test]
fn a_ponytail_agrees_every_time() {
    every_time("pony", chains(1, 4, 0.05, 1.0, 0.76, 1.0), 40);
}

/// Bullet stops the rounds of a whole batch at once, and the game's batches hold meshes that the recording doesn't.
#[test]
fn a_crowd_in_other_batches_agrees() {
    let how = How {
        steps: 600,
        free: 8,
        ..How::default()
    };
    let r = of(
        "crowd",
        &record(&chains(13, 3, 0.5, 2.0, 0.3, 1.0), &rounds(32), &how),
    );
    assert!(r.passed && r.at_other_iterations > 0, "{r:#?}");
}

/// Neither the nudges nor other rounds may excuse something that is really wrong, however small.
#[test]
fn small_faults_still_differ() {
    let fringe = || chains(3, 2, 0.5, 10.0, 0.79, 1.0);
    let differs = |name: &str, h: &Recording| {
        let r = of(&format!("fault_{name}"), h);
        println!("{name}: {} over, {} after a nudge", r.over, r.flipped);
        assert!(!r.passed, "{name}: {r:#?}");
    };
    for (name, key, value) in [
        ("limit", "upper", 0.5001),
        ("spring", "springStiffness", 2.0),
    ] {
        let mut h = record(&fringe(), &rounds(32), &How::default());
        h.head["constraints"][0]["angular"][1][key] = serde_json::json!(value);
        differs(name, &h);
    }
    let mut h = record(&fringe(), &rounds(32), &How::default());
    h.head["constraints"][0]["frameA"]["origin"][0] = serde_json::json!(0.001);
    differs("frame", &h);
    // Too few rounds in a world that is one batch.
    let mut h = record(&fringe(), &rounds(4), &How::default());
    h.head["solver"]["iterations"] = serde_json::json!(32);
    differs("rounds", &h);
}
