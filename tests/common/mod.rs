//! Writes recordings the way the plugin's recorder does, from our own world.
#![allow(dead_code)]
use serde_json::{json, Value};
use smp_sim::system::{Axis, Body, Frame, Joint, Solver, State, World};
use std::path::PathBuf;

pub const DT: f32 = 1.0 / 60.0;
pub const G: f32 = -9.8 / 0.01425;

pub struct Recording {
    pub head: Value,
    /// One entry per step, so a test can spoil one.
    pub steps: Vec<Vec<u8>>,
}

fn place(f: &Frame) -> Value {
    json!({"origin": f.pos, "rotation": f.rot})
}

fn joint(j: &Joint) -> Value {
    let l = |of: &dyn Fn(&Axis) -> Value| -> Value { j.axes[..3].iter().map(of).collect() };
    let on = |v: i32| json!(v != 0);
    let angular = |a: &Axis| {
        json!({"lower": a.lower, "upper": a.upper, "bounce": a.bounce, "stopERP": a.stop_erp, "stopCFM": a.stop_cfm,
            "springEnabled": on(a.spring), "springStiffness": a.stiffness, "springStiffnessLimited": on(a.stiffness_limited),
            "springDamping": a.damping, "springDampingLimited": on(a.damping_limited), "equilibrium": a.equilibrium,
            "nonHookeanStiffness": a.nh_stiffness, "nonHookeanDamping": a.nh_damping, "motorEnabled": on(a.motor),
            "servoEnabled": on(a.servo), "servoTarget": a.servo_target, "targetVelocity": a.target_velocity,
            "maxMotorForce": a.max_motor_force})
    };
    json!({"bodyA": j.a, "bodyB": j.b, "enabled": j.enabled != 0, "type": "generic6dofSpring2",
        "frameA": place(&j.frame_a), "frameB": place(&j.frame_b), "rotationOrder": 0,
        "linear": {"lower": l(&|a| json!(a.lower)), "upper": l(&|a| json!(a.upper)), "stopERP": l(&|a| json!(a.stop_erp)),
            "stopCFM": l(&|a| json!(a.stop_cfm)), "springEnabled": l(&|a| on(a.spring)),
            "springStiffness": l(&|a| json!(a.stiffness)), "springStiffnessLimited": l(&|a| on(a.stiffness_limited)),
            "springDamping": l(&|a| json!(a.damping)), "springDampingLimited": l(&|a| on(a.damping_limited)),
            "equilibrium": l(&|a| json!(a.equilibrium)), "nonHookeanStiffness": l(&|a| json!(a.nh_stiffness)),
            "nonHookeanDamping": l(&|a| json!(a.nh_damping)), "motorEnabled": l(&|a| on(a.motor)),
            "servoEnabled": l(&|a| on(a.servo)), "servoTarget": l(&|a| json!(a.servo_target)),
            "targetVelocity": l(&|a| json!(a.target_velocity)), "maxMotorForce": l(&|a| json!(a.max_motor_force))},
        "angular": j.axes[3..].iter().map(angular).collect::<Value>()})
}

pub fn bone(name: &str, b: &Body) -> Value {
    json!({"name": name, "kinematic": b.kinematic != 0, "boundary": false, "inverseMass": b.inv_mass,
        "inverseInertiaLocal": b.inv_inertia, "linearDamping": b.linear_damping, "angularDamping": b.angular_damping})
}

pub fn header(
    names: &[&str],
    bodies: &[Body],
    joints: &[Joint],
    s: &Solver,
    steps: usize,
) -> Value {
    json!({"version": 1, "steps": steps, "stepsRecorded": steps, "ended": "complete", "filter": "",
        "worldGravity": [0.0, 0.0, G], "wind": {"enabled": true, "speed": [0.0, 0.0, 0.0], "time": 0.0},
        "solver": {"iterations": s.iterations, "tau": s.tau, "damping": s.damping, "friction": s.friction,
            "restitution": s.restitution, "erp": s.erp, "erp2": s.erp2, "globalCfm": s.global_cfm,
            "warmstartingFactor": s.warmstarting, "linearSlop": s.linear_slop, "maxErrorReduction": s.max_error_reduction,
            "sor": s.sor, "splitImpulse": s.split_impulse != 0, "splitImpulseTurnErp": s.split_impulse_turn_erp,
            "solverMode": s.mode},
        "layout": {}, "bodies": names.iter().zip(bodies).map(|(n, b)| bone(n, b)).collect::<Value>(),
        "constraints": joints.iter().map(joint).collect::<Value>(),
        "meshes": [{"name": "hair", "vertexCount": 2}]})
}

pub fn step_bytes(
    frame: u32,
    offset: [f32; 3],
    bodies: &[Body],
    pre: &[State],
    post: &[State],
    change: Option<&Value>,
    contacts: &[[i32; 2]],
) -> Vec<u8> {
    let mut b = vec![];
    b.extend(frame.to_le_bytes());
    for v in [DT, offset[0], offset[1], offset[2]] {
        b.extend(v.to_le_bytes());
    }
    b.extend((if change.is_some() { 2u32 } else { 0 }).to_le_bytes());
    if let Some(c) = change {
        let text = c.to_string();
        b.extend((text.len() as u32).to_le_bytes());
        b.extend(text.as_bytes());
    }
    let short = |s: &State| [&s.at.pos[..], &s.at.rot, &s.lin, &s.ang].concat();
    for (s, k) in pre.iter().zip(bodies) {
        let long = [
            &short(s)[..],
            &s.ilin,
            &s.iang,
            &s.force,
            &s.torque,
            &[k.kinematic as f32],
        ]
        .concat();
        long.iter().for_each(|v| b.extend(v.to_le_bytes()));
    }
    post.iter()
        .flat_map(short)
        .for_each(|v| b.extend(v.to_le_bytes()));
    b.extend((contacts.len() as u32).to_le_bytes());
    for c in contacts {
        c.iter().for_each(|v| b.extend(v.to_le_bytes()));
        b.extend([0; 72]);
    }
    // The one mesh: flags, then two vertices.
    b.extend([0; 4 + 2 * 16]);
    b
}

/// A head and two strands of two bones, which sway as the head goes to and fro. `sway` 0 keeps the head still.
pub fn hair(steps: usize, sway: f32, weight: f32) -> Recording {
    hair_with(steps, sway, weight, [1.0; 3])
}

/// `factor`: the first bone's angular factor, which a recording doesn't hold.
pub fn hair_with(steps: usize, sway: f32, weight: f32, factor: [f32; 3]) -> Recording {
    let names = [
        "NPC Head [Head]",
        "Strand A1",
        "Strand A2",
        "hdtSSEPhysics_AutoRename_Head_0000002A Strand B1",
        "Strand B2",
    ];
    let head = Body {
        kinematic: 1,
        inv_mass: 0.0,
        inv_inertia: [0.0; 3],
        ..Body::default()
    };
    let strand = Body {
        inv_mass: 1.0 / 0.7,
        inv_inertia: [0.3, 0.4, 0.5],
        linear_damping: 0.3,
        angular_damping: 0.6,
        ..Body::default()
    };
    let first = Body {
        angular_factor: factor,
        ..strand
    };
    let bodies = [head, first, strand, strand, strand];
    let tie = |a: usize, b: usize, from: [f32; 3]| {
        let mut j = Joint::new(a, b);
        j.frame_a.pos = from;
        j.frame_a.rot = [0.1, 0.2, 0.3, 0.927_361_85];
        j.frame_b.rot = j.frame_a.rot;
        j.axes[..3].fill(Axis {
            lower: -0.2,
            upper: 0.2,
            stiffness: 60.0,
            damping: 2.0,
            ..Axis::default()
        });
        j.axes[3..].fill(Axis {
            lower: -0.6,
            upper: 0.6,
            // Bullet holds back a spring that is too stiff for the step; this one isn't.
            stiffness: 200.0,
            damping: 5.0,
            ..Axis::default()
        });
        j
    };
    let joints = [
        tie(0, 1, [4.0, 0.0, -1.0]),
        tie(1, 2, [0.0, 0.0, -5.0]),
        tie(0, 3, [-4.0, 0.0, -1.0]),
        tie(3, 4, [0.0, 0.0, -5.0]),
    ];
    let solver = Solver {
        iterations: 32,
        ..Solver::default()
    };
    let mut w = World::new(&solver, &bodies, &joints);
    let at = |x: f32, z: f32| {
        let mut s = State::default();
        s.at.pos = [x, 0.0, z];
        s
    };
    let mut pre = vec![
        at(0.0, 0.0),
        at(4.0, -1.0),
        at(4.0, -6.0),
        at(-4.0, -1.0),
        at(-4.0, -6.0),
    ];
    for (i, s) in pre.iter().enumerate() {
        w.set_state(i, s);
    }
    let mut out = vec![];
    for n in 0..steps {
        let speed = sway * (n as f32 * DT * 7.0).cos();
        let mut now = w.state(0);
        (now.lin, now.ilin) = ([speed, speed / 3.0, 0.0], [speed, speed / 3.0, 0.0]);
        (now.ang, now.iang) = ([0.0, 0.0, speed / 40.0], [0.0, 0.0, speed / 40.0]);
        w.set_state(0, &now);
        for i in 1..5 {
            w.set_force(i, [0.0, 0.0, 0.7 * G * weight], [0.0; 3]);
        }
        pre = (0..5).map(|i| w.state(i)).collect();
        w.step(DT);
        let post: Vec<State> = (0..5).map(|i| w.state(i)).collect();
        out.push(step_bytes(
            n as u32,
            [100.0, 50.0, 120.0],
            &bodies,
            &pre,
            &post,
            None,
            &[],
        ));
    }
    Recording {
        head: header(&names, &bodies, &joints, &solver, steps),
        steps: out,
    }
}

impl Recording {
    /// The path of its header.
    pub fn write(&self, name: &str) -> PathBuf {
        let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
        let json = dir.join(format!("{name}.json"));
        std::fs::write(&json, self.head.to_string()).unwrap();
        std::fs::write(dir.join(format!("{name}.bin")), self.steps.concat()).unwrap();
        json
    }

    pub fn set_float(&mut self, step: usize, float: usize, v: f32) {
        // After the frame, five words of head and flags.
        let at = 24 + 4 * float;
        self.steps[step][at..at + 4].copy_from_slice(&v.to_le_bytes());
    }

    pub fn float(&self, step: usize, float: usize) -> f32 {
        let at = 24 + 4 * float;
        f32::from_le_bytes(self.steps[step][at..at + 4].try_into().unwrap())
    }
}
