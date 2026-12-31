mod common;
use common::hair;
use serde_json::json;
use smp_sim::system::Tie;
use smp_sim::trace::Trace;

fn error(r: &common::Recording, name: &str) -> String {
    Trace::open(&r.write(name)).err().expect("it must be refused")
}

#[test]
fn a_recording_is_read_to_its_last_byte() {
    let r = hair(20, 40.0, 1.0);
    let t = Trace::open(&r.write("whole")).unwrap();
    assert_eq!((t.steps.len(), t.links.len(), t.left_over_bytes), (20, 4, 0));
    let s = &t.steps[7];
    assert_eq!((s.frame, s.dt, s.offset), (7, common::DT, [100.0, 50.0, 120.0]));
    assert_eq!(s.kinematic, [true, false, false, false, false]);
    assert_eq!(s.pre[2].at.pos[2], r.float(7, 2 * 26 + 2));
    assert_eq!(s.pre[2].force[2], r.float(7, 2 * 26 + 21));
    assert_eq!(s.post[4].ang[2], r.float(7, 5 * 26 + 4 * 13 + 12));
    assert_eq!(t.bones[3].node(), "Strand B1");
    assert_eq!(t.bones[1].node(), "Strand A1");
    let Some(Tie::Generic(j)) = t.links[1].joint else { panic!() };
    assert_eq!(j.axes[4].stiffness, 200.0);
}

#[test]
fn a_recording_that_a_crash_cut_off_keeps_its_whole_steps() {
    let mut r = hair(20, 40.0, 1.0);
    r.steps[19].truncate(300);
    let e = error(&r, "short");
    assert!(e.contains("step 19: the file ends inside it"), "{e}");
    r.head["ended"] = json!("running");
    r.head["stepsRecorded"] = json!(0);
    let t = Trace::open(&r.write("cut")).unwrap();
    assert_eq!((t.steps.len(), t.left_over_bytes), (19, 300));
}

#[test]
fn a_lost_step_is_told() {
    let mut r = hair(5, 40.0, 1.0);
    r.steps.pop();
    let e = error(&r, "lost");
    assert!(e.contains("4 steps, but the header counts 5"), "{e}");
}

#[test]
fn wrong_values_are_told_with_their_place() {
    let mut r = hair(5, 40.0, 1.0);
    r.set_float(3, 26 + 7, f32::NAN);
    let e = error(&r, "nan");
    assert!(e.contains("step 3: body 1 has a value that is no number"), "{e}");
    let mut r = hair(5, 40.0, 1.0);
    r.head["bodies"][2]["inverseMass"] = json!(null);
    assert!(error(&r, "null").contains("null"));
    let mut r = hair(5, 40.0, 1.0);
    r.head["constraints"][2]["bodyB"] = json!(9);
    let e = error(&r, "body");
    assert!(e.contains("constraint 2: it names a body that isn't there"), "{e}");
    let mut r = hair(5, 40.0, 1.0);
    r.head["version"] = json!(2);
    assert!(error(&r, "version").contains("format version 2 is not known"));
}

#[test]
fn a_stiff_spring_is_read_with_all_its_settings() {
    let mut r = hair(5, 40.0, 1.0);
    let place = |origin: [f32; 3], rotation: [f32; 4]| json!({"origin": origin, "rotation": rotation});
    r.head["constraints"][1] = json!({"bodyA": 2, "bodyB": 1, "enabled": false, "type": "stiffSpring", "minDistance": 1.0,
        "maxDistance": 3.0, "stiffness": 4.0, "damping": 5.0, "equilibrium": 2.0, "correctiveLimit": true,
        "hardLimit": false, "solverIterations": 7, "oldDiff": 0.5,
        "rigToLocalA": place([1.0, 0.0, 0.0], [0.0, 0.0, 0.70710677, 0.70710677]),
        "rigToLocalB": place([0.0, 0.0, 2.0], [0.0, 0.0, 0.0, 1.0])});
    let t = Trace::open(&r.write("spring")).unwrap();
    let l = &t.links[1];
    let Some(Tie::Spring(s)) = l.joint else { panic!() };
    assert_eq!((s.a, s.b, s.enabled, s.shortest, s.longest, s.rest), (2, 1, 0, 1.0, 3.0, 2.0));
    assert_eq!((s.stiffness, s.damping, s.corrective, s.hard, s.rounds, l.memory), (4.0, 5.0, 1, 0, 7, 0.5));
    // From the node to the centre of mass: the other way round, so the quarter turn takes the place along.
    let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-6);
    assert!(near(t.touch[2].middle.pos, [0.0, 1.0, 0.0]), "{:?}", t.touch[2].middle);
    assert!(near(t.touch[1].middle.pos, [0.0, 0.0, -2.0]), "{:?}", t.touch[1].middle);
}
