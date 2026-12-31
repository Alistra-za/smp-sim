//! A system built from files against the one the plugin built, as a recording's header has it.
use crate::build::System;
use crate::drive::GRAVITY;
use crate::place::{add, length, times};
use crate::system::{Axis, Frame, Tie};
use crate::touch::{Mesh, Shared};
use crate::trace::{BoneRef, MeshInfo, Trace};
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct Off {
    pub what: &'static str,
    pub by: f64,
    pub at: String,
}

#[derive(Debug, Serialize)]
pub struct Against {
    pub bones: usize,
    pub ties: usize,
    pub meshes: usize,
    /// The largest difference of each kind: masses and the like by share, joint places in units, their turns in
    /// radians, a joint's settings by share.
    pub worst: Vec<Off>,
    /// What isn't the same at all.
    pub wrong: Vec<String>,
    /// What the comparison can't tell.
    pub notes: Vec<String>,
    /// Every value over its limit.
    pub over: Vec<String>,
    /// The recording has the same joints in another order. Removing any armour or hair in the game shuffles them.
    pub shuffled: bool,
    /// Where its bones begin in the recording, and which joints are its, in our order.
    #[serde(skip)]
    pub first: usize,
    #[serde(skip)]
    pub links: Vec<usize>,
    /// How far a joint may be off, in units.
    #[serde(skip)]
    room: f64,
}

/// Rounding far below what a file's numbers mean. For joint places it grows with the place: see `room`.
const LIMITS: [(&str, f64); 4] = [("bones", 1e-4), ("joint places", 2e-2), ("joint turns", 2e-3), ("joint settings", 1e-4)];

impl Against {
    pub fn agrees(&self) -> bool {
        self.wrong.is_empty() && self.over.is_empty()
    }

    fn off(&mut self, kind: usize, by: f64, at: impl Fn() -> String) {
        let (w, (what, most)) = (&mut self.worst[kind], LIMITS[kind]);
        let most = if kind == 1 { self.room } else { most };
        if by > w.by || by.is_nan() {
            (w.by, w.at) = (by, at());
        }
        if !(by <= most) {
            self.over.push(format!("{what}, by {by:.1e}: {}", at()));
        }
    }
}

fn share(a: f32, b: f32) -> f64 {
    f64::from((a - b).abs()) / f64::from(b.abs()).max(1e-3)
}

fn values(a: &Axis) -> [(&'static str, f32); 18] {
    [
        ("lower limit", a.lower),
        ("upper limit", a.upper),
        ("bounce", a.bounce),
        ("stopERP", a.stop_erp),
        ("stopCFM", a.stop_cfm),
        ("stiffness", a.stiffness),
        ("damping", a.damping),
        ("equilibrium", a.equilibrium),
        ("non-Hookean stiffness", a.nh_stiffness),
        ("non-Hookean damping", a.nh_damping),
        ("servo target", a.servo_target),
        ("target velocity", a.target_velocity),
        ("motor force", a.max_motor_force),
        ("spring on", a.spring as f32),
        ("stiffness limited", a.stiffness_limited as f32),
        ("damping limited", a.damping_limited as f32),
        ("motor on", a.motor as f32),
        ("servo on", a.servo as f32),
    ]
}

fn apart(a: &Frame, b: &Frame) -> (f64, f64) {
    let place = length(add(a.pos, times(b.pos, -1.0)));
    let d = a.inverse().then(b).rot;
    (place.into(), 2.0 * f64::from(length([d[0], d[1], d[2]])).min(1.0).asin())
}

/// Finds the system among the recording's by its bones' names. When several actors wear the same, the one that fits best.
pub fn against(t: &Trace, s: &System) -> Result<Against, String> {
    let n = s.bones.len();
    let same = |first: usize| t.bones[first..first + n].iter().zip(&s.bones).all(|(r, o)| r.node().eq_ignore_ascii_case(&o.name));
    let any_order = |first: usize| {
        let mut a: Vec<_> = t.bones[first..first + n].iter().map(|b| b.node().to_ascii_lowercase()).collect();
        let mut b: Vec<_> = s.bones.iter().map(|b| b.name.to_ascii_lowercase()).collect();
        a.sort();
        b.sort();
        a == b
    };
    if n == 0 || n > t.bones.len() {
        return Err(format!("the files give {n} bones, the recording has {}", t.bones.len()));
    }
    let places = 0..=t.bones.len() - n;
    let first: Vec<usize> = places.clone().filter(|i| same(*i)).collect();
    if first.is_empty() {
        return Err(match places.clone().find(|i| any_order(*i)) {
            Some(_) => "the bones are the recording's, in another order. Is every mesh there that the physics file names?".into(),
            None => {
                let known = |o: &&crate::build::Bone| !t.bones.iter().any(|r| r.node().eq_ignore_ascii_case(&o.name));
                let missing: Vec<_> = s.bones.iter().filter(known).map(|b| &b.name[..]).collect();
                match missing.is_empty() {
                    true => format!(
                        "the recording has no system with just these {n} bones. Is every mesh there that the physics file names?"
                    ),
                    false => format!("not in the recording: {}", missing.join(", ")),
                }
            }
        });
    }
    let each = first.iter().map(|i| one(t, s, *i));
    let mut best = each.min_by_key(|a| a.wrong.len() + a.over.len()).ok_or("nothing to compare")?;
    if first.len() > 1 {
        best.notes
            .push(format!("the recording has these bones {} times; this is the one that fits best", first.len()));
    }
    Ok(best)
}

/// Against the bones that begin at `first`.
fn one(t: &Trace, s: &System, first: usize) -> Against {
    let n = s.bones.len();
    // The plugin builds where the actor stands: far from the world's middle a float holds fewer digits.
    let far = t.steps.first().map_or(0.0, |s| s.offset.iter().fold(0.0f32, |m, v| m.max(v.abs())));
    let mut a = Against {
        room: LIMITS[1].1.max(6.0 * f64::from(far.next_up() - far)),
        bones: n,
        ties: s.ties.len(),
        meshes: s.meshes.len(),
        worst: LIMITS
            .map(|(what, _)| Off {
                what,
                by: 0.0,
                at: String::new(),
            })
            .into(),
        wrong: vec![],
        over: vec![],
        notes: vec![],
        shuffled: false,
        first,
        links: vec![],
    };
    for (r, o) in t.bones[a.first..].iter().zip(&s.bones) {
        let (body, ours) = (r.body(), &o.body);
        if body.kinematic != ours.kinematic {
            a.wrong.push(format!("{}: only one of the two follows the skeleton", o.name));
            continue;
        }
        if body.kinematic == 0 {
            let mut pairs = vec![
                ("mass", ours.inv_mass, body.inv_mass),
                ("linear damping", ours.linear_damping, body.linear_damping),
                ("angular damping", ours.angular_damping, body.angular_damping),
            ];
            pairs.extend(ours.inv_inertia.iter().zip(body.inv_inertia).map(|(a, b)| ("inertia", *a, b)));
            if let Some(g) = r.gravity {
                pairs.push(("gravity", o.gravity * GRAVITY, g[2]));
            }
            for (what, x, y) in pairs {
                a.off(0, share(x, y), || format!("{} of {}: {x}, not {y}", what, o.name));
            }
        }
    }
    meshes(t, s, &mut a);
    let ours = a.first..a.first + n;
    let theirs = (0..t.links.len()).filter(|i| ours.contains(&t.links[*i].a) && ours.contains(&t.links[*i].b));
    let mut left: Vec<usize> = theirs.collect();
    for l in t.links.iter().filter(|l| ours.contains(&l.a) != ours.contains(&l.b)) {
        a.wrong.push(format!("the recording also joins {} - {}", t.bones[l.a].node(), t.bones[l.b].node()));
    }
    if left.len() != s.ties.len() {
        a.wrong.push(format!("{} joints, the recording has {}", s.ties.len(), left.len()));
        return a;
    }
    let mut bounce = false;
    for o in &s.ties {
        let [x, y] = o.ends();
        let name = format!("{} - {}", s.bones[x].name, s.bones[y].name);
        let kind = match o {
            Tie::Generic(_) => "generic6dofSpring2",
            Tie::Spring(_) => "stiffSpring",
            Tie::Cone(..) => "coneTwist",
        };
        let same = |i: &usize| (t.links[*i].a, t.links[*i].b, &t.links[*i].kind[..]) == (x + a.first, y + a.first, kind);
        let Some(at) = left.iter().position(same) else {
            a.wrong.push(format!("the recording has no {kind} {name}"));
            continue;
        };
        a.shuffled |= at > 0;
        let i = left.remove(at);
        a.links.push(i);
        let r = &t.links[i];
        let (mut sits, mut sat) = (*o, r.joint);
        let pairs = sits.frames().into_iter().zip(sat.iter_mut().flat_map(|r| r.frames()));
        for (which, (x, y)) in ["A", "B"].iter().zip(pairs) {
            let (place, turn) = apart(x, y);
            a.off(1, place, || format!("{name}, frame {which}"));
            a.off(2, turn, || format!("{name}, frame {which}"));
        }
        match (o, r.joint) {
            (Tie::Generic(o), Some(Tie::Generic(r))) => {
                for (i, (o, r)) in o.axes.iter().zip(&r.axes).enumerate() {
                    let mut o = *o;
                    if i > 2 {
                        // Bullet writes the world's own over them when the axis is first held, so they do nothing.
                        (o.stop_erp, o.stop_cfm) = (r.stop_erp, r.stop_cfm);
                    } else {
                        bounce |= o.bounce != 0.0;
                        o.bounce = r.bounce;
                    }
                    for ((what, x), (_, y)) in values(&o).into_iter().zip(values(r)) {
                        a.off(3, share(x, y), || format!("{name}, axis {i}, {what}: {x}, not {y}"));
                    }
                }
            }
            (Tie::Spring(o), Some(Tie::Spring(r))) => {
                for (end, middle) in [x, y].into_iter().zip(t.links[i].middles.iter().flatten()) {
                    let (place, turn) = apart(&s.bones[end].touch.middle, middle);
                    let bone = &s.bones[end].name;
                    a.off(1, place, || format!("{name}, centre of mass of {bone}"));
                    a.off(2, turn, || format!("{name}, centre of mass of {bone}"));
                }
                // Its lengths come from places in the world, as the joints' places do.
                for (x, y) in [(o.shortest, r.shortest), (o.longest, r.longest), (o.rest, r.rest)] {
                    a.off(1, f64::from((x - y).abs()), || format!("{name}, length of a stiff spring: {x}, not {y}"));
                }
                for (what, x, y) in [
                    ("stiffness", o.stiffness, r.stiffness),
                    ("damping", o.damping, r.damping),
                    ("corrective", o.corrective as f32, r.corrective as f32),
                    ("hard", o.hard as f32, r.hard as f32),
                    ("solver-iterations", o.rounds as f32, r.rounds as f32),
                ] {
                    a.off(3, share(x, y), || format!("{name}, stiff spring, {what}: {x}, not {y}"));
                }
            }
            (Tie::Cone(o), Some(Tie::Cone(r))) => {
                for (what, x, y) in [
                    ("swingSpan1", o.swing[0], r.swing[0]),
                    ("swingSpan2", o.swing[1], r.swing[1]),
                    ("twistSpan", o.twist, r.twist),
                    ("limitSoftness", o.softness, r.softness),
                    ("biasFactor", o.bias, r.bias),
                    ("relaxationFactor", o.relaxation, r.relaxation),
                    ("damping", o.damping, r.damping),
                ] {
                    a.off(3, share(x, y), || format!("{name}, cone twist, {what}: {x}, not {y}"));
                }
            }
            _ => a.wrong.push(format!("joint {name} is a {} in the recording", r.kind)),
        }
    }
    if s.bones.iter().any(|b| b.body.kinematic == 0 && b.body.angular_factor != [1.0; 3]) {
        a.notes.push("a recording leaves the angular-factor out, so that isn't compared".into());
    }
    if bounce {
        a.notes.push("a recording leaves the linearBounce out, so that isn't compared".into());
    }
    a
}

/// The collision meshes, as the plugin's code arranges them. Its code does it here too, so they are the same to the last
/// bit or something is wrong. Where a point lies in its mesh isn't recorded, but where it was in the first step is.
fn meshes(t: &Trace, s: &System, a: &mut Against) {
    let first = a.first as i32;
    let ours = first..first + s.bones.len() as i32;
    // An actor's own bones: the same mesh on somebody else has others.
    let mine = |m: &&MeshInfo| !m.skin_bones.is_empty() && m.skin_bones.iter().all(|b| ours.contains(&b.body));
    let mut left: Vec<usize> = (0..t.meshes.len()).filter(|i| mine(&&t.meshes[*i])).collect();
    let mut w = s.world(&t.solver);
    let start = t.steps.first().and_then(|st| Some((st, st.pre.get(a.first..a.first + s.bones.len())?)));
    let posed = start.and_then(|(st, pre)| {
        let posed = t.posed(0..1).next()?.map_err(|e| a.wrong.push(e)).ok()?;
        // What the game had switched off touches nothing here either, or its partner would be posed only here.
        for (i, o) in s.meshes.iter().enumerate() {
            if let Some(r) = left.iter().find(|r| t.meshes[**r].name.eq_ignore_ascii_case(&o.name)) {
                w.disable(i, posed[*r].disabled);
            }
        }
        pre.iter().enumerate().for_each(|(i, p)| w.set_state(i, p));
        w.step(st.dt);
        Some(posed)
    });
    if t.steps.is_empty() && !s.meshes.is_empty() {
        let lost =
            "the recording has no step: where the collision meshes lie, their bones' margin-multiplier and which of them are \
                    switched off aren't compared";
        a.notes.push(lost.into());
    }
    if !s.meshes.is_empty() {
        let lost = "a recording leaves the bones' friction, rollingFriction and restitution out, so those aren't compared";
        a.notes.push(lost.into());
    }
    for (i, o) in s.meshes.iter().enumerate() {
        let Some(at) = left.iter().position(|r| t.meshes[*r].name.eq_ignore_ascii_case(&o.name)) else {
            a.wrong.push(format!("the recording has no collision mesh {}", o.name));
            continue;
        };
        let which = left.remove(at);
        let r = &t.meshes[which];
        let low = |w: &[String]| {
            let mut w: Vec<_> = w.iter().map(|w| w.to_ascii_lowercase()).collect();
            w.sort();
            w.dedup();
            w
        };
        let bodies = |b: &[BoneRef]| {
            let mut b: Vec<_> = b.iter().map(|b| b.body - first).collect();
            b.sort();
            b
        };
        let sorted = |b: &[i32]| {
            let mut b = b.to_vec();
            b.sort();
            b.dedup();
            b
        };
        let is = w.arranged(i);
        let kind = if o.triangles.is_some() {
            "per-triangle"
        } else {
            "per-vertex"
        };
        let points = r.vertex_bones.as_chunks().0.iter().zip(r.vertex_weights.as_chunks().0);
        let same = [
            ("kind", r.shape == kind),
            ("sharing", Shared::named(&r.shared) == Some(o.shared)),
            ("margin", r.margin == o.margin),
            ("penetration", o.triangles.is_none() || r.penetration == o.penetration),
            ("tags", low(&r.tags) == low(&o.tags)),
            ("tags to touch", low(&r.can_collide_with_tags) == low(&o.can_tags)),
            ("tags not to touch", low(&r.no_collide_with_tags) == low(&o.no_tags)),
            ("bones to touch", bodies(&r.can_collide_with_bones) == sorted(&o.can_bones)),
            ("bones not to touch", bodies(&r.no_collide_with_bones) == sorted(&o.no_bones)),
            ("bones", r.skin_bones.iter().map(|b| b.body - first).eq(o.bones.iter().map(|b| b.body))),
            (
                "weight thresholds",
                r.skin_bones.iter().map(|b| b.weight_threshold).eq(o.bones.iter().map(|b| b.threshold)),
            ),
            ("points", points.eq(is.points.iter().map(|p| (&p.bones, &p.weights)))),
            ("triangles", r.triangles == is.triangles.as_flattened()),
            ("points that touch", r.vertices == is.touching),
            ("groups of triangles", r.triangle_groups == is.triangle_groups.as_flattened()),
            ("groups of points", r.vertex_groups == is.point_groups.as_flattened()),
        ];
        for (what, _) in same.iter().filter(|s| !s.1) {
            a.wrong.push(format!("collision mesh {}: other {what} than in the recording", o.name));
        }
        let Some(p) = posed.as_ref().map(|p| &p[which]) else {
            continue;
        };
        let rival = |m: &Mesh| {
            let same = m.disable_tag.eq_ignore_ascii_case(&o.disable_tag) && m.disable_priority == o.disable_priority;
            !o.disable_tag.is_empty() && !m.disabled && same
        };
        match (o.disabled, p.disabled) {
            (true, false) if s.meshes.iter().any(rival) => a.notes.push(format!(
                "{}: another mesh has its disable-tag and priority, and chance decides which of them is on",
                o.name
            )),
            (true, false) => a
                .wrong
                .push(format!("collision mesh {}: its disable-tag switches it off, not so in the recording", o.name)),
            (false, true) => a
                .notes
                .push(format!("{} is switched off in the recording, where another mesh with its tag is on", o.name)),
            _ => {}
        }
        let places = w.places(i);
        // The plugin doesn't move the points of a mesh that comes near no other.
        let idle = |p: &[[f32; 4]]| p.iter().all(|p| *p == [0.0; 4]);
        if p.disabled || idle(&places) || idle(&p.places) {
            a.notes
                .push(format!("{} comes near no other mesh in the first step: where its points lie and its bones' margin-multiplier aren't compared", o.name));
        } else if places.len() == p.places.len() {
            let pairs = || places.iter().zip(&p.places);
            let far = pairs().flat_map(|(x, y)| (0..3).map(|k| (x[k] - y[k]).abs())).fold(0.0, f32::max);
            let margin = pairs().map(|(x, y)| (x[3] - y[3]).abs()).fold(0.0, f32::max);
            if far > 0.01 {
                let blend =
                    "the game blends the _0 and _1 meshes by the actor's weight, and RaceMenu changes faces; smp-sim has only \
                             the file's shape. Record at weight 0 or 100 and give the file of that weight";
                a.notes.push(blend.into());
            }
            for (what, by) in [("points lie", far), ("margins, times margin-multiplier, are", margin)] {
                if !(by <= 0.01) {
                    a.wrong.push(format!("collision mesh {}: its {what} up to {by:.2} off", o.name));
                }
            }
        }
    }
    // One without points is what the plugin makes of a shape without weights.
    let more = left.iter().map(|r| &t.meshes[*r]).filter(|r| r.vertex_count > 0);
    more.for_each(|r| a.wrong.push(format!("the recording also has the collision mesh {}", r.name)));
}

/// Puts the built bones and joints in the place of the recorded ones, so that a replay shows what the files give.
pub fn stand_in(t: &mut Trace, s: &System, a: &Against) {
    for (i, o) in s.bones.iter().enumerate() {
        t.bones[a.first + i].set_body(&o.body);
        t.angular_factors[a.first + i] = o.body.angular_factor;
        t.touch[a.first + i] = o.touch;
    }
    for (i, o) in a.links.iter().zip(&s.ties) {
        t.links[*i].joint = Some(o.between(|b| b + a.first));
    }
}
