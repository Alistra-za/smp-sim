//! Many steps: the bones that follow the skeleton go where the recording has them, the hair goes by itself.
use crate::check::{apart, contacts, reasons, strands, Now};
use crate::system::{State, Tie};
use crate::trace::Trace;
use serde::Serialize;

/// A simulated bone that is further from where its last step left it was moved by something else: a reset, a teleport,
/// a wall. In units.
const MOVED: f64 = 0.01;

#[derive(Debug, Clone, Serialize)]
pub struct Moment {
    pub step: usize,
    /// Seconds since the first step.
    pub time: f32,
    /// How far the worst bone is from the recording, in units, and which it is.
    pub off: f64,
    pub bone: String,
    /// Some of the hair was put back onto the recording before this step.
    pub restarted: bool,
    #[serde(skip)]
    pub ours: Vec<State>,
}

/// After each step from `from` on. The forces and contacts are the
/// recorded ones. Bones that touch something outside the recording, or hang on a joint we don't run, stay on the recording.
pub fn replay(t: &Trace, from: usize) -> Vec<Moment> {
    let mut now = Now::new(t);
    let joints = now.joints();
    let mut w = now.world(t, &joints);
    let mut out: Vec<Moment> = vec![];
    let mut time = 0.0;
    let mut held = vec![true; t.bones.len()];
    // A second world has the recording's own places: for what the plugin does between two steps, and for what stiff
    // springs keep from one to the next.
    let mut still = now.world(t, &joints);
    let springs = joints.iter().any(|j| matches!(j, Tie::Spring(_)));
    // How many frames end between this step and the next. One too short for a step shortens the springs all the same, and
    // shows only as a number left out. A damaged file may leave out billions.
    let ends = |n: usize| t.steps.get(n + 1).map_or(1, |next| next.frame.wrapping_sub(t.steps[n].frame).min(100));
    for (n, s) in t.steps.iter().enumerate() {
        let before = (n > from).then(|| &t.steps[n - 1]);
        // After a frame the plugin shortens hard springs, still with that frame's lengths and middle.
        let left: Option<Vec<State>> = before.map(|b| {
            b.post.iter().enumerate().for_each(|(i, p)| still.set_state(i, p));
            (0..ends(n - 1)).for_each(|_| still.limit_springs(0));
            if b.offset != s.offset {
                still.recentre(b.offset, s.offset);
            }
            (0..b.post.len()).map(|i| still.state(i)).collect()
        });
        if now.take(s) {
            let joints = now.joints();
            now.tell(&mut w, s, &joints);
            now.tell(&mut still, s, &joints);
        }
        let memory = still.memory();
        if springs {
            s.pre.iter().enumerate().for_each(|(i, p)| still.set_state(i, p));
            still.step(s.dt);
        }
        if n < from {
            continue;
        }
        let moves = |i: &usize| now.bodies[*i].kinematic == 0;
        let why = reasons(t, &now, s);
        // A strand is put back when something moved one of its bones, or when it was held until now.
        let strand = strands(&now, s);
        let mut back = vec![before.is_none(); now.bodies.len()];
        if let Some(left) = left {
            for i in (0..now.bodies.len()).filter(moves).filter(|i| why[*i].is_none()) {
                back[strand[i]] |= held[i] || apart(&left[i], &s.pre[i])[0] > MOVED;
            }
        }
        let back: Vec<bool> = (0..back.len()).map(|i| back[strand[i]] && moves(&i)).collect();
        let restarted = back.contains(&true);
        if let Some(b) = before {
            if b.offset != s.offset {
                w.recentre(b.offset, s.offset);
            }
        }
        for (i, p) in s.pre.iter().enumerate() {
            held[i] = !moves(&i) || why[i].is_some();
            match back[i] || held[i] {
                true => w.set_state(i, p),
                false => w.set_force(i, p.force, p.torque),
            }
        }
        if springs {
            let recorded = |j: &Tie| j.ends().into_iter().any(|i| moves(&i) && (back[i] || held[i]));
            let kept = w.memory().into_iter().zip(memory).zip(now.joints());
            w.remember(&kept.map(|((ours, theirs), j)| if recorded(&j) { theirs } else { ours }).collect::<Vec<_>>());
        }
        w.give_contacts(&contacts(s));
        w.step(s.dt);
        time += s.dt;
        let ours: Vec<State> = (0..now.bodies.len()).map(|i| w.state(i)).collect();
        (0..ends(n)).for_each(|_| w.limit_springs(0));
        let far = (0..ours.len()).filter(moves).filter(|i| why[*i].is_none());
        let far = far.map(|i| (apart(&ours[i], &s.post[i])[0], i)).max_by(|a, b| a.0.total_cmp(&b.0));
        out.push(Moment {
            step: n,
            time,
            off: far.map_or(0.0, |f| f.0),
            bone: far.map_or(String::new(), |f| t.bones[f.1].name.clone()),
            restarted,
            ours,
        });
    }
    out
}
