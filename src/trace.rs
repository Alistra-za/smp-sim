//! Reads what the plugin's recorder writes: `<name>.json` and `<name>.bin` (hdtTraceRecorder.cpp, format version 1).
use crate::system::{Axis, Body, Cone, Frame, Joint, Solver, Spring, State, Tie};
use crate::touch::{Contact, Mesh, Point, Shared, SkinBone, Touch};
use serde::Deserialize;
use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom};
use std::path::Path;

type V3 = [f32; 3];

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Bone {
    pub name: String,
    pub kinematic: bool,
    /// Outside the recording's filter: its own joints may be missing.
    pub boundary: bool,
    inverse_mass: f32,
    inverse_inertia_local: V3,
    linear_damping: f32,
    angular_damping: f32,
    /// None for one that follows the skeleton.
    pub gravity: Option<V3>,
}

impl Bone {
    pub fn set_body(&mut self, b: &Body) {
        self.kinematic = b.kinematic != 0;
        (self.inverse_mass, self.inverse_inertia_local) = (b.inv_mass, b.inv_inertia);
        (self.linear_damping, self.angular_damping) = (b.linear_damping, b.angular_damping);
    }

    /// Without what the plugin puts before the name of a bone it had to add to the skeleton.
    pub fn node(&self) -> &str {
        let n = self.name.strip_prefix("hdtSSEPhysics_AutoRename_");
        let n = n.and_then(|n| n.split_once(' ')).map(|(_, n)| n);
        n.unwrap_or(&self.name)
    }

    pub fn body(&self) -> Body {
        Body {
            kinematic: self.kinematic as i32,
            inv_mass: self.inverse_mass,
            inv_inertia: self.inverse_inertia_local,
            linear_damping: self.linear_damping,
            angular_damping: self.angular_damping,
            // Not recorded; `Trace::angular_factors` has what the caller knows of it.
            angular_factor: [1.0; 3],
        }
    }
}

#[derive(Deserialize)]
struct Place {
    origin: V3,
    rotation: [f32; 4],
}

impl Place {
    fn frame(&self) -> Frame {
        Frame {
            pos: self.origin,
            rot: self.rotation,
        }
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Linear {
    lower: V3,
    upper: V3,
    #[serde(rename = "stopERP")]
    stop_erp: V3,
    #[serde(rename = "stopCFM")]
    stop_cfm: V3,
    spring_enabled: [bool; 3],
    spring_stiffness: V3,
    spring_stiffness_limited: [bool; 3],
    spring_damping: V3,
    spring_damping_limited: [bool; 3],
    equilibrium: V3,
    non_hookean_stiffness: V3,
    non_hookean_damping: V3,
    motor_enabled: [bool; 3],
    servo_enabled: [bool; 3],
    servo_target: V3,
    target_velocity: V3,
    max_motor_force: V3,
}

impl Linear {
    fn axis(&self, i: usize) -> Axis {
        Axis {
            lower: self.lower[i],
            upper: self.upper[i],
            stop_erp: self.stop_erp[i],
            stop_cfm: self.stop_cfm[i],
            stiffness: self.spring_stiffness[i],
            damping: self.spring_damping[i],
            equilibrium: self.equilibrium[i],
            nh_stiffness: self.non_hookean_stiffness[i],
            nh_damping: self.non_hookean_damping[i],
            servo_target: self.servo_target[i],
            target_velocity: self.target_velocity[i],
            max_motor_force: self.max_motor_force[i],
            spring: self.spring_enabled[i] as i32,
            stiffness_limited: self.spring_stiffness_limited[i] as i32,
            damping_limited: self.spring_damping_limited[i] as i32,
            motor: self.motor_enabled[i] as i32,
            servo: self.servo_enabled[i] as i32,
            // The linear bounce and the motor's ERP and CFM are not recorded.
            ..Axis::default()
        }
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Angular {
    lower: f32,
    upper: f32,
    bounce: f32,
    #[serde(rename = "stopERP")]
    stop_erp: f32,
    #[serde(rename = "stopCFM")]
    stop_cfm: f32,
    spring_enabled: bool,
    spring_stiffness: f32,
    spring_stiffness_limited: bool,
    spring_damping: f32,
    spring_damping_limited: bool,
    equilibrium: f32,
    non_hookean_stiffness: f32,
    non_hookean_damping: f32,
    motor_enabled: bool,
    servo_enabled: bool,
    servo_target: f32,
    target_velocity: f32,
    max_motor_force: f32,
}

impl Angular {
    fn axis(&self) -> Axis {
        Axis {
            lower: self.lower,
            upper: self.upper,
            bounce: self.bounce,
            stop_erp: self.stop_erp,
            stop_cfm: self.stop_cfm,
            stiffness: self.spring_stiffness,
            damping: self.spring_damping,
            equilibrium: self.equilibrium,
            nh_stiffness: self.non_hookean_stiffness,
            nh_damping: self.non_hookean_damping,
            servo_target: self.servo_target,
            target_velocity: self.target_velocity,
            max_motor_force: self.max_motor_force,
            spring: self.spring_enabled as i32,
            stiffness_limited: self.spring_stiffness_limited as i32,
            damping_limited: self.spring_damping_limited as i32,
            motor: self.motor_enabled as i32,
            servo: self.servo_enabled as i32,
            ..Axis::default()
        }
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Generic {
    frame_a: Place,
    frame_b: Place,
    rotation_order: i32,
    linear: Linear,
    angular: [Angular; 3],
}

/// A joint of the recording.
#[derive(Debug, Clone)]
pub struct Link {
    pub kind: String,
    pub a: usize,
    pub b: usize,
    /// None for a kind we can't run.
    pub joint: Option<Tie>,
    /// How far a stiff spring was from its rest before the first step.
    pub memory: f32,
    /// The way from each bone's node to its centre of mass, of which a stiff spring makes use.
    pub middles: Option<[Frame; 2]>,
    pub enabled: bool,
}

impl Link {
    /// Bones' centres of mass are recorded only with their stiff springs.
    pub fn tell(&self, touch: &mut [Touch]) {
        if let Some([a, b]) = self.middles {
            (touch[self.a].middle, touch[self.b].middle) = (a, b);
        }
    }

    fn read(v: serde_json::Value, bodies: usize) -> Result<Link, String> {
        #[derive(Deserialize)]
        #[serde(rename_all = "camelCase")]
        struct Ends {
            body_a: usize,
            body_b: usize,
            enabled: bool,
            #[serde(rename = "type")]
            kind: String,
        }
        let e: Ends = Deserialize::deserialize(&v).map_err(|e| e.to_string())?;
        if e.body_a >= bodies || e.body_b >= bodies {
            return Err("it names a body that isn't there".into());
        }
        #[derive(Deserialize)]
        #[serde(rename_all = "camelCase")]
        struct Stiff {
            min_distance: f32,
            max_distance: f32,
            equilibrium: f32,
            stiffness: f32,
            damping: f32,
            corrective_limit: bool,
            hard_limit: bool,
            solver_iterations: i32,
            // A change in the middle leaves it out.
            #[serde(default)]
            old_diff: f32,
            rig_to_local_a: Place,
            rig_to_local_b: Place,
        }
        #[derive(Deserialize)]
        #[serde(rename_all = "camelCase")]
        struct Twist {
            frame_a: Place,
            frame_b: Place,
            swing_span1: f32,
            swing_span2: f32,
            twist_span: f32,
            limit_softness: f32,
            bias_factor: f32,
            relaxation_factor: f32,
            damping: f32,
        }
        let told = |e: serde_json::Error| e.to_string();
        let (a, b, enabled) = (e.body_a as i32, e.body_b as i32, e.enabled as i32);
        let (mut memory, mut middles) = (0.0, None);
        let joint = match e.kind.as_str() {
            "generic6dofSpring2" => {
                let g: Generic = serde_json::from_value(v).map_err(told)?;
                if g.rotation_order != 0 {
                    return Err(format!("rotation order {} is not known", g.rotation_order));
                }
                Some(Tie::Generic(Joint {
                    a,
                    b,
                    enabled,
                    frame_a: g.frame_a.frame(),
                    frame_b: g.frame_b.frame(),
                    axes: std::array::from_fn(|i| match i {
                        0..3 => g.linear.axis(i),
                        _ => g.angular[i - 3].axis(),
                    }),
                }))
            }
            "stiffSpring" => {
                let s: Stiff = serde_json::from_value(v).map_err(told)?;
                memory = s.old_diff;
                middles = Some([s.rig_to_local_a.frame().inverse(), s.rig_to_local_b.frame().inverse()]);
                Some(Tie::Spring(Spring {
                    a,
                    b,
                    enabled,
                    shortest: s.min_distance,
                    longest: s.max_distance,
                    rest: s.equilibrium,
                    stiffness: s.stiffness,
                    damping: s.damping,
                    corrective: s.corrective_limit as i32,
                    hard: s.hard_limit as i32,
                    rounds: s.solver_iterations,
                }))
            }
            "coneTwist" => {
                let c: Twist = serde_json::from_value(v).map_err(told)?;
                Some(Tie::Cone(Cone {
                    a,
                    b,
                    enabled,
                    frame_a: c.frame_a.frame(),
                    frame_b: c.frame_b.frame(),
                    swing: [c.swing_span1, c.swing_span2],
                    twist: c.twist_span,
                    softness: c.limit_softness,
                    bias: c.bias_factor,
                    relaxation: c.relaxation_factor,
                    damping: c.damping,
                }))
            }
            _ => None,
        };
        Ok(Link {
            kind: e.kind,
            a: e.body_a,
            b: e.body_b,
            joint,
            memory,
            middles,
            enabled: e.enabled,
        })
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
struct Settings {
    iterations: i32,
    tau: f32,
    damping: f32,
    friction: f32,
    restitution: f32,
    erp: f32,
    erp2: f32,
    global_cfm: f32,
    warmstarting_factor: f32,
    linear_slop: f32,
    max_error_reduction: f32,
    sor: f32,
    split_impulse: bool,
    split_impulse_turn_erp: f32,
    solver_mode: i32,
}

impl Settings {
    fn solver(&self) -> Solver {
        Solver {
            iterations: self.iterations,
            split_impulse: self.split_impulse as i32,
            mode: self.solver_mode,
            tau: self.tau,
            damping: self.damping,
            friction: self.friction,
            restitution: self.restitution,
            erp: self.erp,
            erp2: self.erp2,
            global_cfm: self.global_cfm,
            warmstarting: self.warmstarting_factor,
            linear_slop: self.linear_slop,
            max_error_reduction: self.max_error_reduction,
            sor: self.sor,
            split_impulse_turn_erp: self.split_impulse_turn_erp,
            // The three thresholds are not recorded; they are fixed in the plugin's source.
            ..Solver::default()
        }
    }
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct MeshInfo {
    pub name: String,
    pub vertex_count: u32,
    /// The physics file it came with, by number.
    pub system: usize,
    pub shared: String,
    pub shape: String,
    pub margin: f32,
    pub penetration: f32,
    pub tags: Vec<String>,
    pub can_collide_with_tags: Vec<String>,
    pub no_collide_with_tags: Vec<String>,
    pub can_collide_with_bones: Vec<BoneRef>,
    pub no_collide_with_bones: Vec<BoneRef>,
    pub triangles: Vec<u32>,
    pub vertices: Vec<u32>,
    pub skin_bones: Vec<BoneRef>,
    /// Four to a point.
    pub vertex_bones: Vec<u32>,
    pub vertex_weights: Vec<f32>,
    /// First, count, and 1 when it all follows the skeleton.
    pub triangle_groups: Vec<u32>,
    pub vertex_groups: Vec<u32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct BoneRef {
    pub name: String,
    /// -1 when the recording leaves it out.
    pub body: i32,
    #[serde(default)]
    pub weight_threshold: f32,
}

impl MeshInfo {
    /// As the plugin had it, but its points must be posed from the recording: where they lie in the mesh isn't recorded.
    /// None when a bone of it isn't in the recording.
    pub fn mesh(&self) -> Option<Mesh> {
        let bodies = |b: &[BoneRef]| b.iter().map(|b| (b.body >= 0).then_some(b.body)).collect::<Option<Vec<_>>>();
        let bone = |b: &BoneRef| SkinBone {
            body: b.body,
            to_bone: Frame::default(),
            scale: 1.0,
            centre: [0.0; 3],
            radius: 0.0,
            threshold: b.weight_threshold,
        };
        bodies(&self.skin_bones)?;
        let (points, bones) = (self.vertex_count as usize, self.skin_bones.len() as u32);
        let whole = self.vertex_bones.len() == 4 * points && self.vertex_weights.len() == 4 * points && points > 0;
        if !whole || self.vertex_bones.iter().any(|b| *b >= bones) || self.triangles.iter().any(|p| *p >= self.vertex_count) {
            return None;
        }
        let point = |(b, w): (&[u32; 4], &[f32; 4])| Point {
            pos: [0.0; 3],
            weights: *w,
            bones: *b,
        };
        let points = self.vertex_bones.as_chunks().0.iter().zip(self.vertex_weights.as_chunks().0);
        Some(Mesh {
            name: self.name.clone(),
            system: self.system,
            shared: Shared::named(&self.shared)?,
            disabled: false,
            disable_tag: String::new(),
            disable_priority: 0,
            margin: self.margin,
            penetration: self.penetration,
            bones: self.skin_bones.iter().map(bone).collect(),
            points: points.map(point).collect(),
            triangles: (self.shape == "per-triangle").then(|| self.triangles.as_chunks().0.to_vec()),
            tags: self.tags.clone(),
            can_tags: self.can_collide_with_tags.clone(),
            no_tags: self.no_collide_with_tags.clone(),
            can_bones: bodies(&self.can_collide_with_bones)?,
            no_bones: bodies(&self.no_collide_with_bones)?,
            posed: true,
        })
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Head {
    version: u32,
    steps_recorded: usize,
    ended: String,
    solver: Settings,
    bodies: Vec<Bone>,
    constraints: Vec<serde_json::Value>,
    meshes: Vec<MeshInfo>,
}

/// What changed before a step: a bone's scale, a kinematic switch, a setting.
#[derive(Debug, Clone, Default)]
pub struct Changes {
    pub bodies: Vec<(usize, Bone)>,
    pub links: Vec<(usize, Link)>,
    pub solver: Option<Solver>,
}

/// A mesh's points in one step.
pub struct Posed {
    pub disabled: bool,
    /// Place and the margin's factor.
    pub places: Vec<[f32; 4]>,
}

#[derive(Debug, Clone)]
pub struct Step {
    pub frame: u32,
    pub dt: f32,
    /// Where the middle that places are counted from stands in the world.
    pub offset: V3,
    pub wind: bool,
    pub changes: Option<Changes>,
    pub pre: Vec<State>,
    pub kinematic: Vec<bool>,
    /// Place and the two speeds; the rest is 0.
    pub post: Vec<State>,
    /// A body outside the recording is -1.
    pub contacts: Vec<Contact>,
    /// Where the meshes' points stand in the .bin.
    points_at: u64,
}

pub struct Trace {
    pub ended: String,
    pub bones: Vec<Bone>,
    pub links: Vec<Link>,
    pub solver: Solver,
    pub meshes: Vec<MeshInfo>,
    pub steps: Vec<Step>,
    /// By bone. The recorder leaves them out, so they are 1 unless [`Trace::set_angular_factor`] says otherwise.
    pub angular_factors: Vec<V3>,
    /// By bone. Not recorded either: friction shows in the contacts and the margin in the points, but `restitution` and
    /// `rollingFriction` nowhere.
    pub touch: Vec<Touch>,
    /// Of a last step that a crash cut off.
    pub left_over_bytes: u64,
    bin: std::path::PathBuf,
}

struct Bin {
    from: BufReader<File>,
    left: u64,
}

/// The file ended inside a step.
struct Cut;

impl Bin {
    fn bytes(&mut self, n: u64) -> Result<Vec<u8>, Cut> {
        if n > self.left {
            return Err(Cut);
        }
        let mut b = vec![0; n as usize];
        self.from.read_exact(&mut b).map_err(|_| Cut)?;
        self.left -= n;
        Ok(b)
    }

    fn skip(&mut self, n: u64) -> Result<(), Cut> {
        if n > self.left {
            return Err(Cut);
        }
        self.from.seek_relative(n as i64).map_err(|_| Cut)?;
        self.left -= n;
        Ok(())
    }

    fn word(&mut self) -> Result<u32, Cut> {
        let b = self.bytes(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    fn floats(&mut self, n: usize) -> Result<Vec<f32>, Cut> {
        let b = self.bytes(4 * n as u64)?;
        Ok(b.chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect())
    }
}

fn v3(f: &[f32]) -> V3 {
    [f[0], f[1], f[2]]
}

/// A step, or why the file is wrong. `Err(None)`: it ended inside the step.
fn step(f: &mut Bin, bodies: usize, meshes: &[MeshInfo]) -> Result<Step, Option<String>> {
    let cut = |_: Cut| None;
    let frame = f.word().map_err(cut)?;
    let head = f.floats(4).map_err(cut)?;
    let flags = f.word().map_err(cut)?;
    if flags & !3 != 0 {
        return Err(Some(format!("flags {flags:#x} are not known")));
    }
    let changes = match flags & 2 {
        0 => None,
        _ => {
            let n = f.word().map_err(cut)?;
            let text = f.bytes(n.into()).map_err(cut)?;
            Some(changes(&text, bodies).map_err(|e| Some(format!("changed values: {e}")))?)
        }
    };
    let pre = f.floats(26 * bodies).map_err(cut)?;
    let post = f.floats(13 * bodies).map_err(cut)?;
    let bad = |of: &[f32], each: usize| of.iter().position(|v| !v.is_finite()).map(|n| n / each);
    if let Some(n) = bad(&pre, 26).or_else(|| bad(&post, 13)) {
        return Err(Some(format!("body {n} has a value that is no number")));
    }
    if !(head.iter().all(|v| v.is_finite()) && head[0] > 0.0 && head[0] < 1.0) {
        return Err(Some(format!("its length is {} s", head[0])));
    }
    let count = f.word().map_err(cut)?;
    let raw = f.bytes(u64::from(count) * 80).map_err(cut)?;
    let contacts = raw.as_chunks::<80>().0.iter().map(|c| {
        let word = |n: usize| [c[4 * n], c[4 * n + 1], c[4 * n + 2], c[4 * n + 3]];
        let float = |n: usize| f32::from_le_bytes(word(n + 2));
        let three = |n: usize| [float(n), float(n + 1), float(n + 2)];
        let c = Contact {
            a: i32::from_le_bytes(word(0)),
            b: i32::from_le_bytes(word(1)),
            on_a: three(0),
            on_b: three(3),
            normal: three(6),
            distance: float(9),
            friction: float(11),
        };
        match [c.a, c.b].into_iter().find(|n| *n >= bodies as i32) {
            Some(n) => Err(Some(format!("a contact names body {n}"))),
            None => Ok(c),
        }
    });
    let contacts = contacts.collect::<Result<_, Option<String>>>()?;
    let points_at = f.from.stream_position().map_err(|_| None)?;
    for m in meshes {
        f.skip(4 + 16 * u64::from(m.vertex_count)).map_err(cut)?;
    }
    let state = |v: &[f32]| State {
        at: Frame {
            pos: v3(v),
            rot: [v[3], v[4], v[5], v[6]],
        },
        lin: v3(&v[7..]),
        ang: v3(&v[10..]),
        ..State::default()
    };
    Ok(Step {
        frame,
        dt: head[0],
        offset: v3(&head[1..]),
        wind: flags & 1 != 0,
        changes,
        kinematic: pre.chunks_exact(26).map(|v| v[25] != 0.0).collect(),
        pre: pre
            .chunks_exact(26)
            .map(|v| State {
                ilin: v3(&v[13..]),
                iang: v3(&v[16..]),
                force: v3(&v[19..]),
                torque: v3(&v[22..]),
                ..state(v)
            })
            .collect(),
        post: post.chunks_exact(13).map(state).collect(),
        contacts,
        points_at,
    })
}

fn changes(text: &[u8], bodies: usize) -> Result<Changes, String> {
    #[derive(Deserialize)]
    struct At<T> {
        index: usize,
        value: T,
    }
    #[derive(Deserialize)]
    struct Block {
        #[serde(default = "Vec::new")]
        bodies: Vec<At<Bone>>,
        #[serde(default = "Vec::new")]
        constraints: Vec<At<serde_json::Value>>,
        solver: Option<Settings>,
    }
    let b: Block = serde_json::from_slice(text).map_err(|e| e.to_string())?;
    let links = b.constraints.into_iter().map(|c| Ok((c.index, Link::read(c.value, bodies)?)));
    Ok(Changes {
        bodies: b.bodies.into_iter().map(|b| (b.index, b.value)).collect(),
        links: links.collect::<Result<_, String>>()?,
        solver: b.solver.map(|s| s.solver()),
    })
}

impl Trace {
    /// `json`: the recording's header. The `.bin` stands beside it.
    pub fn open(json: &Path) -> Result<Trace, String> {
        let told = |e: String| format!("{}: {e}", json.display());
        let text = std::fs::read(json).map_err(|e| told(e.to_string()))?;
        let h: Head = serde_json::from_slice(&text).map_err(|e| told(e.to_string()))?;
        if h.version != 1 {
            return Err(told(format!("format version {} is not known", h.version)));
        }
        let links = h.constraints.into_iter().enumerate();
        let links = links.map(|(i, c)| Link::read(c, h.bodies.len()).map_err(|e| told(format!("constraint {i}: {e}"))));
        let mut t = Trace {
            ended: h.ended,
            links: links.collect::<Result<_, _>>()?,
            solver: h.solver.solver(),
            angular_factors: vec![[1.0; 3]; h.bodies.len()],
            bones: h.bodies,
            meshes: h.meshes,
            steps: vec![],
            touch: vec![],
            left_over_bytes: 0,
            bin: json.with_extension("bin"),
        };
        t.touch = vec![Touch::default(); t.bones.len()];
        t.links.iter().for_each(|l| l.tell(&mut t.touch));
        let bin = json.with_extension("bin");
        t.read(&bin, h.steps_recorded).map_err(|e| format!("{}: {e}", bin.display()))?;
        Ok(t)
    }

    /// Each mesh's points in each of `steps`, one after the other.
    pub fn posed(&self, steps: std::ops::Range<usize>) -> impl Iterator<Item = Result<Vec<Posed>, String>> + '_ {
        let mut file = File::open(&self.bin).map(BufReader::new);
        self.steps[steps].iter().map(move |s| {
            let told = |e: &std::io::Error| format!("{}: {e}", self.bin.display());
            let f = file.as_mut().map_err(|e| told(e))?;
            let mut read = || -> std::io::Result<Vec<Posed>> {
                f.seek(SeekFrom::Start(s.points_at))?;
                let one = |m: &MeshInfo| {
                    let mut b = vec![0; 4 + 16 * m.vertex_count as usize];
                    f.read_exact(&mut b)?;
                    let float = |b: &[u8; 4]| f32::from_le_bytes(*b);
                    let places = b[4..].as_chunks::<16>().0.iter().map(|p| std::array::from_fn(|i| float(&p.as_chunks().0[i])));
                    Ok(Posed {
                        disabled: b[0] & 1 != 0,
                        places: places.collect(),
                    })
                };
                self.meshes.iter().map(one).collect()
            };
            read().map_err(|e| told(&e))
        })
    }

    /// The `angular-factor` of a bone in its physics file.
    pub fn set_angular_factor(&mut self, bone: &str, v: V3) -> Result<(), String> {
        let mut found = false;
        for (b, f) in self.bones.iter().zip(&mut self.angular_factors) {
            if b.node() == bone {
                (*f, found) = (v, true);
            }
        }
        found.then_some(()).ok_or_else(|| format!("no bone {bone} in the recording"))
    }

    fn read(&mut self, bin: &Path, recorded: usize) -> Result<(), String> {
        let mut file = File::open(bin).map_err(|e| e.to_string())?;
        let left = file.seek(SeekFrom::End(0)).map_err(|e| e.to_string())?;
        file.rewind().map_err(|e| e.to_string())?;
        let mut f = Bin {
            from: BufReader::with_capacity(1 << 20, file),
            left,
        };
        // A header that still says "running" was never finished: the game went away.
        let finished = self.ended != "running";
        while f.left > 0 {
            let before = f.left;
            match step(&mut f, self.bones.len(), &self.meshes) {
                Ok(s) => {
                    let known = |c: &Changes| {
                        c.bodies.iter().all(|(i, _)| *i < self.bones.len()) && c.links.iter().all(|(i, _)| *i < self.links.len())
                    };
                    if !s.changes.as_ref().is_none_or(known) {
                        return Err(format!("step {}: it changes something that isn't there", self.steps.len()));
                    }
                    self.steps.push(s);
                }
                Err(None) if !finished => {
                    self.left_over_bytes = before;
                    break;
                }
                Err(e) => {
                    let e = e.unwrap_or_else(|| "the file ends inside it".into());
                    return Err(format!("step {}: {e}", self.steps.len()));
                }
            }
        }
        match finished && self.steps.len() != recorded {
            true => Err(format!("{} steps, but the header counts {recorded}", self.steps.len())),
            false => Ok(()),
        }
    }
}
