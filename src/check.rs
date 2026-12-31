//! One step at a time: put our world where the plugin's stood, step, and compare with where the plugin's went.
use crate::system::{Body, Solver, State, Tie, World};
use crate::touch::{Contact, Touch};
use crate::trace::{Link, Step, Trace};
use serde::Serialize;
use std::collections::BTreeMap;

/// Place in units, turn in radians, speed in units per second, spin in radians per second.
pub const NAMES: [&str; 4] = ["place", "turn", "speed", "spin"];
/// The limits, set on 2026-12-30 before any recording was seen. A step's limit is ten times what one float step in the
/// recorded turns and places does to it, but never below `LEAST` nor above `MOST`.
pub const LEAST: [f64; 4] = [2e-5, 2e-6, 2e-4, 2e-5];
pub const MOST: [f64; 4] = [1e-3, 1e-4, 1e-2, 1e-3];
const TIMES_NOISE: f64 = 10.0;
const NUDGED: usize = 4;
/// Without its joints the hair must be this much further off, or agreeing means nothing.
const BEATS: f64 = 10.0;
/// How often a strand over its limit is tried again with nudged input. At a joint's limit and where the solver stops, the
/// last bit decides between two results that lie far apart, and the recording doesn't hold that bit.
const TRIES: usize = 64;
/// So many random float steps one after the other in the last of them.
const MOST_NUDGES: usize = 8;
/// More of these than one in 200, and a few in a short recording, is no accident.
const FLIPS: f64 = 0.005;
const FEW: f64 = 4.0;
/// Bullet makes one batch of everything below this many objects.
const ONE_BATCH: usize = 32;

pub fn apart(a: &State, b: &State) -> [f64; 4] {
    let d = |a: &[f32], b: &[f32]| {
        let sq = a.iter().zip(b).map(|(a, b)| (f64::from(*a) - f64::from(*b)).powi(2));
        sq.sum::<f64>().sqrt()
    };
    // q and -q are one rotation. The chord is half the angle, well enough below a radian.
    let (q, p) = (a.at.rot, b.at.rot);
    let turn = 2.0 * d(&q, &p).min(d(&q, &p.map(|v| -v)));
    [d(&a.at.pos, &b.at.pos), turn, d(&a.lin, &b.lin), d(&a.ang, &b.ang)]
}

/// As [`apart`], but one float step is no difference in place: tens of thousands of units away it is more than `MOST`.
fn off(ours: &State, post: &State) -> [f64; 4] {
    let mut e = apart(ours, post);
    if ours.at.pos.iter().zip(&post.at.pos).all(|(a, b)| a == b || a.next_up() == *b || a.next_down() == *b) {
        e[0] = 0.0;
    }
    e
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Worst {
    pub error: f64,
    pub limit: f64,
    pub step: usize,
    pub bone: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct Report {
    pub ended: String,
    pub steps: usize,
    pub left_over_bytes: u64,
    /// Pairs of a step and a simulated body that were compared, and those that weren't, by reason.
    pub compared: usize,
    pub left_out: BTreeMap<String, usize>,
    /// By `NAMES`: the error that comes nearest to its limit, or goes furthest over it.
    pub worst: [Worst; 4],
    pub over: usize,
    /// Pairs within their limits only when the solver stops after another number of rounds. That number depends on
    /// everything in the solver's batch, and in these steps we don't have all of it, or not in the game's order.
    pub at_other_iterations: usize,
    /// Pairs within their limits only after a nudge by one float step.
    pub flipped: usize,
    /// Simulated bones that were never compared, and those whose joints did nothing the comparison could show.
    pub never_compared: Vec<String>,
    pub prove_nothing: Vec<String>,
    /// The same for the bones that follow the skeleton: they test the reader, not the joints.
    pub followers: [f64; 4],
    pub followers_over: usize,
    /// Of the speed and the spin, over all compared pairs.
    pub our_error: [f64; 2],
    pub error_without_joints: [f64; 2],
    pub verdict: String,
    pub passed: bool,
}

/// What the recording says is there, kept up to date step by step.
pub struct Now {
    pub bodies: Vec<Body>,
    pub links: Vec<Link>,
    factors: Vec<[f32; 3]>,
    touch: Vec<Touch>,
}

impl Now {
    pub fn new(t: &Trace) -> Now {
        let body = |(b, f): (&crate::trace::Bone, &[f32; 3])| Body {
            angular_factor: *f,
            ..b.body()
        };
        Now {
            bodies: t.bones.iter().zip(&t.angular_factors).map(body).collect(),
            factors: t.angular_factors.clone(),
            links: t.links.clone(),
            touch: t.touch.clone(),
        }
    }

    /// Those that we can run, in the order of a world.
    pub fn joints(&self) -> Vec<Tie> {
        self.links.iter().filter_map(|l| l.joint).collect()
    }

    /// What stiff springs have kept, by the same order, before the first step.
    pub fn memory(&self) -> Vec<f32> {
        self.links.iter().filter(|l| l.joint.is_some()).map(|l| l.memory).collect()
    }

    pub fn world(&self, t: &Trace, joints: &[Tie]) -> World {
        let mut w = World::with(&t.solver, &self.bodies, joints, &self.touch, &[]);
        w.remember(&self.memory());
        w
    }

    /// Takes what changed before this step into itself; true when it did.
    pub fn take(&mut self, s: &Step) -> bool {
        let mut changed = s.changes.is_some();
        if let Some(c) = &s.changes {
            for (i, b) in &c.bodies {
                self.bodies[*i] = Body {
                    angular_factor: self.factors[*i],
                    ..b.body()
                };
            }
            for (i, l) in &c.links {
                self.links[*i] = l.clone();
                l.tell(&mut self.touch);
            }
        }
        for (b, k) in self.bodies.iter_mut().zip(&s.kinematic) {
            changed |= (b.kinematic != 0) != *k;
            b.kinematic = *k as i32;
        }
        changed
    }

    /// Tells a world. Joints between two followers are switched off for good by a step, so all are set again.
    pub fn tell(&self, w: &mut World, s: &Step, joints: &[Tie]) {
        for (i, b) in self.bodies.iter().enumerate() {
            w.set_body(i, b);
            w.set_touch(i, &self.touch[i]);
        }
        for (i, j) in joints.iter().enumerate() {
            w.set_tie(i, j);
        }
        if let Some(solver) = s.changes.as_ref().and_then(|c| c.solver.as_ref()) {
            w.set_solver(solver);
        }
    }
}

/// Why each body can't be compared in this step. A reason goes for all bodies that joints tie to it.
pub fn reasons(t: &Trace, now: &Now, s: &Step) -> Vec<Option<&'static str>> {
    let mut why: Vec<Option<&'static str>> = vec![None; now.bodies.len()];
    let moves = |i: usize| now.bodies[i].kinematic == 0;
    for (i, b) in t.bones.iter().enumerate() {
        if b.boundary && moves(i) {
            why[i] = Some("its own joints are outside the recording's filter");
        }
    }
    let on = |l: &&Link| l.enabled;
    for l in now.links.iter().filter(on).filter(|l| l.joint.is_none()) {
        for i in [l.a, l.b] {
            why[i] = Some("a joint of a kind we don't run");
        }
    }
    for c in s.contacts.iter().filter(|c| c.a.min(c.b) < 0) {
        if let Ok(i) = usize::try_from(c.a.max(c.b)) {
            why[i] = Some("it touches something outside the recording");
        }
    }
    let touching = touching(now, s);
    // A follower isn't pushed by anything, so nothing spreads through it.
    loop {
        let mut more = false;
        let tied = now.links.iter().filter(on).filter(|l| moves(l.a) && moves(l.b)).map(|l| (l.a, l.b));
        for (a, b) in tied.chain(touching.iter().copied()) {
            for (from, to) in [(a, b), (b, a)] {
                if why[from].is_some() && why[to].is_none() {
                    why[to] = why[from];
                    more = true;
                }
            }
        }
        if !more {
            break why;
        }
    }
}

/// The moving bodies that touch each other.
fn touching(now: &Now, s: &Step) -> Vec<(usize, usize)> {
    let moves = |i: &i32| usize::try_from(*i).is_ok_and(|i| now.bodies[i].kinematic == 0);
    s.contacts.iter().filter(|c| moves(&c.a) && moves(&c.b)).map(|c| (c.a as usize, c.b as usize)).collect()
}

/// The recorded contacts between bodies of the recording.
pub fn contacts(s: &Step) -> Vec<Contact> {
    s.contacts.iter().filter(|c| c.a >= 0 && c.b >= 0).copied().collect()
}

/// Up, down or not at all by one float step. The same every run.
struct Dice(u64);

impl Dice {
    fn nudge(&mut self, v: &mut f32) {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        *v = match self.0 % 3 {
            0 => v.next_up(),
            1 => v.next_down(),
            _ => *v,
        };
    }

    fn nudge_all(&mut self, v: &mut [f32]) {
        v.iter_mut().for_each(|v| self.nudge(v));
    }
}

fn run(w: &mut World, s: &Step, pre: &[State], memory: &[f32]) {
    w.remember(memory);
    for (i, p) in pre.iter().enumerate() {
        w.set_state(i, p);
    }
    w.give_contacts(&contacts(s));
    w.step(s.dt);
}

/// Bodies that joints or contacts tie together have one number.
pub fn strands(now: &Now, s: &Step) -> Vec<usize> {
    let mut of: Vec<usize> = (0..now.bodies.len()).collect();
    let moves = |i: usize| now.bodies[i].kinematic == 0;
    let tied = now.links.iter().filter(|l| l.enabled && moves(l.a) && moves(l.b)).map(|l| (l.a, l.b));
    for (a, b) in tied.chain(touching(now, s)) {
        let (keep, gone) = (of[a], of[b]);
        of.iter_mut().filter(|n| **n == gone).for_each(|n| *n = keep);
    }
    of
}

/// The errors of each strand's bodies at the number of rounds that suits the strand best.
fn at_best_iterations(w: &mut World, solver: &Solver, s: &Step, memory: &[f32], strand: &[usize], limit: &[f64; 4]) -> Vec<[f64; 4]> {
    let far = |e: &[f64; 4]| (0..4).map(|q| e[q] / limit[q]).fold(0.0, f64::max);
    let mut best = vec![(f64::INFINITY, [f64::INFINITY; 4]); strand.len()];
    for iterations in 1..=solver.iterations {
        w.set_solver(&Solver {
            iterations,
            residual_threshold: 0.0,
            ..*solver
        });
        run(w, s, &s.pre, memory);
        let errors: Vec<_> = s.post.iter().enumerate().map(|(i, p)| off(&w.state(i), p)).collect();
        for (n, first) in strand.iter().enumerate() {
            let whole = |of: &[[f64; 4]]| (0..of.len()).filter(|i| strand[*i] == *first).map(|i| far(&of[i])).fold(0.0, f64::max);
            let score = whole(&errors);
            if score < best[n].0 {
                best[n] = (score, errors[n]);
            }
        }
    }
    w.set_solver(solver);
    best.into_iter().map(|(_, e)| e).collect()
}

/// The errors after a nudge that brings the whole strand within its limits, if one of [`TRIES`] does.
fn after_a_nudge(w: &mut World, dice: &mut Dice, joints: &[Tie], s: &Step, memory: &[f32], members: &[usize], limit: &[f64; 4]) -> Option<Vec<[f64; 4]>> {
    (0..TRIES).find_map(|n| {
        // Bullet's own nine numbers drift from the four recorded by a few float steps, so later tries go further.
        let times = 1 + n * MOST_NUDGES / TRIES;
        let mut more = |v: &mut [f32]| (0..times).for_each(|_| dice.nudge_all(v));
        for (i, j) in joints.iter().enumerate() {
            let mut j = *j;
            j.frames().into_iter().for_each(|f| more(&mut f.rot));
            w.set_tie(i, &j);
        }
        let mut pre = s.pre.clone();
        for p in &mut pre {
            more(&mut p.at.pos);
            more(&mut p.at.rot);
        }
        run(w, s, &pre, memory);
        let errors: Vec<_> = members.iter().map(|i| off(&w.state(*i), &s.post[*i])).collect();
        errors.iter().all(|e| (0..4).all(|q| e[q] <= limit[q])).then_some(errors)
    })
}

pub fn check(t: &Trace) -> Report {
    let mut now = Now::new(t);
    let mut solver = t.solver;
    let mut dice = Dice(0x9E37_79B9_7F4A_7C15);
    // The recorder writes a joint's turn as four numbers and Bullet keeps nine, so that is rounded too.
    let mut nudged_joints = |joints: &[Tie]| -> Vec<Tie> {
        let mut out = joints.to_vec();
        for j in &mut out {
            j.frames().into_iter().for_each(|f| dice.nudge_all(&mut f.rot));
        }
        out
    };
    let loose = |joints: &[Tie]| -> Vec<Tie> { joints.iter().map(|j| j.off()).collect() };
    let joints = now.joints();
    let mut ours = now.world(t, &joints);
    let mut without = now.world(t, &loose(&joints));
    let mut others: Vec<World> = (0..NUDGED).map(|_| now.world(t, &nudged_joints(&joints))).collect();
    let mut kept = now.memory();
    let mut poses = Dice(0x2545_F491_4F6C_DD1D);

    let mut r = Report {
        ended: t.ended.clone(),
        steps: t.steps.len(),
        left_over_bytes: t.left_over_bytes,
        compared: 0,
        left_out: BTreeMap::new(),
        worst: Default::default(),
        over: 0,
        at_other_iterations: 0,
        flipped: 0,
        never_compared: vec![],
        prove_nothing: vec![],
        followers: [0.0; 4],
        followers_over: 0,
        our_error: [0.0; 2],
        error_without_joints: [0.0; 2],
        verdict: String::new(),
        passed: false,
    };
    // By bone: how often compared, our error and the one without joints, of speed and spin.
    let mut each = vec![(0usize, [0f64; 2], [0f64; 2]); t.bones.len()];
    let mut ever = vec![false; t.bones.len()];
    for (n, s) in t.steps.iter().enumerate() {
        if let Some(new) = s.changes.as_ref().and_then(|c| c.solver) {
            solver = new;
        }
        if now.take(s) {
            let joints = now.joints();
            now.tell(&mut ours, s, &joints);
            now.tell(&mut without, s, &loose(&joints));
            for w in &mut others {
                now.tell(w, s, &nudged_joints(&joints));
            }
        }
        // Every step is run several times, and a stiff spring's force depends on the step before.
        let memory = std::mem::take(&mut kept);
        run(&mut ours, s, &s.pre, &memory);
        kept = ours.memory();
        run(&mut without, s, &s.pre, &memory);
        for w in &mut others {
            let mut pre = s.pre.clone();
            for p in &mut pre {
                poses.nudge_all(&mut p.at.pos);
                poses.nudge_all(&mut p.at.rot);
            }
            run(w, s, &pre, &memory);
        }
        let why = reasons(t, &now, s);
        let simulated: Vec<usize> = (0..now.bodies.len()).filter(|i| now.bodies[*i].kinematic == 0).collect();
        let mut noise = [0f64; 4];
        for i in simulated.iter().filter(|i| why[**i].is_none()) {
            for w in &others {
                let d = apart(&w.state(*i), &ours.state(*i));
                noise = std::array::from_fn(|q| noise[q].max(d[q]));
            }
        }
        let limit: [f64; 4] = std::array::from_fn(|q| (TIMES_NOISE * noise[q]).clamp(LEAST[q], MOST[q]));
        let mut errors: Vec<_> = s.post.iter().enumerate().map(|(i, p)| off(&ours.state(i), p)).collect();
        let over = |e: &[f64; 4]| (0..4).any(|q| e[q].is_nan() || e[q] > limit[q]);
        let mut other = vec![false; errors.len()];
        let suspect = simulated.iter().any(|i| why[*i].is_none() && over(&errors[*i]));
        // Collision meshes are objects too in the plugin's world, and move with their bones.
        let batches = why.iter().any(Option::is_some) || simulated.len() + t.meshes.len() >= ONE_BATCH;
        let strand = if suspect { strands(&now, s) } else { vec![] };
        if suspect && batches {
            let best = at_best_iterations(&mut ours, &solver, s, &memory, &strand, &limit);
            let bad: Vec<usize> = simulated.iter().filter(|i| over(&errors[**i])).map(|i| strand[*i]).collect();
            for i in 0..errors.len() {
                if bad.contains(&strand[i]) {
                    errors[i] = best[i];
                    other[i] = true;
                }
            }
        }
        let mut flipped = vec![false; errors.len()];
        if suspect {
            let mut bad: Vec<usize> = simulated.iter().filter(|i| why[**i].is_none() && over(&errors[**i])).map(|i| strand[*i]).collect();
            bad.dedup();
            let joints = now.joints();
            for first in bad {
                let members: Vec<usize> = simulated.iter().copied().filter(|i| strand[*i] == first).collect();
                if let Some(e) = after_a_nudge(&mut others[0], &mut poses, &joints, s, &memory, &members, &limit) {
                    for (i, e) in members.into_iter().zip(e) {
                        (flipped[i], other[i]) = (over(&errors[i]), false);
                        errors[i] = e;
                    }
                }
            }
        }
        let own: Vec<State> = (0..errors.len()).map(|i| without.state(i)).collect();
        for (i, post) in s.post.iter().enumerate() {
            let e = errors[i];
            if now.bodies[i].kinematic != 0 {
                r.followers = std::array::from_fn(|q| r.followers[q].max(e[q]));
                r.followers_over += (0..4).any(|q| e[q] > MOST[q]) as usize;
                continue;
            }
            ever[i] = true;
            if let Some(why) = why[i] {
                *r.left_out.entry(why.into()).or_default() += 1;
                continue;
            }
            r.compared += 1;
            r.flipped += flipped[i] as usize;
            r.over += over(&e) as usize;
            r.at_other_iterations += (other[i] && !over(&e)) as usize;
            for q in 0..4 {
                let w = &mut r.worst[q];
                if w.bone.is_empty() || e[q].is_nan() || e[q] / limit[q] > w.error / w.limit {
                    *w = Worst {
                        error: e[q],
                        limit: limit[q],
                        step: n,
                        bone: t.bones[i].name.clone(),
                    };
                }
            }
            let loose = apart(&own[i], post);
            for q in 0..2 {
                r.our_error[q] += e[q + 2];
                r.error_without_joints[q] += loose[q + 2];
                each[i].1[q] += e[q + 2];
                each[i].2[q] += loose[q + 2];
            }
            each[i].0 += 1;
        }
    }
    let beats = |n: usize, ours: &[f64; 2], without: &[f64; 2]| {
        (0..2).any(|q| without[q] > BEATS * ours[q].max(LEAST[q + 2] * n as f64))
    };
    for (i, (n, ours, without)) in each.iter().enumerate().filter(|(i, _)| ever[*i]) {
        let name = t.bones[i].name.clone();
        match *n {
            0 => r.never_compared.push(name),
            n if !beats(n, ours, without) => r.prove_nothing.push(name),
            _ => {}
        }
    }
    let beats = beats(r.compared, &r.our_error, &r.error_without_joints);
    r.verdict = match () {
        _ if r.compared == 0 => "nothing could be compared".into(),
        _ if r.followers_over > 0 => "the bones that only follow the skeleton are off: the recording is read wrongly".into(),
        _ if r.over > 0 => format!("differs: {} of {} are over their limit", r.over, r.compared),
        _ if r.flipped as f64 > FLIPS * r.compared as f64 + FEW => {
            format!("differs: {} of {} fit only after a nudge", r.flipped, r.compared)
        }
        _ if !beats => "agrees, but proves nothing: without its joints the hair does the same".into(),
        _ => {
            r.passed = true;
            match r.never_compared.len() {
                0 => "agrees".into(),
                n => format!("agrees, but {n} bones were never compared"),
            }
        }
    };
    r
}
