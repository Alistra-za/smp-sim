mod common;
use common::{bone, hair, hair_with, step_bytes, Recording};
use serde_json::json;
use smp_sim::check::{check, strands, Now, Report};
use smp_sim::system::Body;
use smp_sim::trace::Trace;

fn of(r: &Recording, name: &str) -> Report {
    check(&Trace::open(&r.write(name)).unwrap())
}

#[test]
fn our_own_recording_agrees() {
    let r = of(&hair(200, 40.0, 1.0), "agrees");
    assert!(r.passed, "{r:#?}");
    assert_eq!((r.compared, r.over, r.followers_over), (800, 0, 0));
}

#[test]
fn a_joint_that_is_one_per_cent_stiffer_differs() {
    let mut h = hair(200, 40.0, 1.0);
    for axis in 0..3 {
        h.head["constraints"][1]["angular"][axis]["springStiffness"] = json!(202.0);
    }
    let r = of(&h, "stiffer");
    assert!(!r.passed && r.over > 0, "{r:#?}");
    assert!(r.verdict.starts_with("differs"));
}

#[test]
fn a_moved_frame_other_iterations_or_a_lost_joint_differ() {
    let mut h = hair(100, 40.0, 1.0);
    h.head["constraints"][0]["frameA"]["origin"] = json!([4.01, 0.0, -1.0]);
    assert!(of(&h, "frame").over > 0);
    let mut h = hair(100, 40.0, 1.0);
    h.head["solver"]["iterations"] = json!(2);
    assert!(of(&h, "iterations").over > 0);
    let mut h = hair(100, 40.0, 1.0);
    h.head["constraints"].as_array_mut().unwrap().pop();
    assert!(of(&h, "joint").over > 0);
}

/// Our own recording says nothing about the plugin when the hair hardly moves.
#[test]
fn hair_at_rest_proves_nothing() {
    let r = of(&hair(100, 0.0, 0.0), "rest");
    assert_eq!((r.over, r.passed), (0, false), "{r:#?}");
    assert!(r.verdict.contains("proves nothing"));
}

/// Writes step `n` anew. `name`: tests run side by side, so each has its own file.
fn again(h: &mut Recording, name: &str, n: usize, change: Option<&serde_json::Value>, contacts: &[[i32; 2]]) {
    let t = Trace::open(&h.write(name)).unwrap();
    let bodies: Vec<Body> = t.bones.iter().map(|b| b.body()).collect();
    let s = &t.steps[n];
    h.steps[n] = step_bytes(s.frame, s.offset, &bodies, &s.pre, &s.post, change, contacts);
}

#[test]
fn a_touched_strand_is_left_out_and_the_other_one_isnt() {
    let mut h = hair(50, 40.0, 1.0);
    again(&mut h, "touched", 20, None, &[[2, -1]]);
    let r = of(&h, "touched");
    assert_eq!((r.compared, r.left_out["it touches something outside the recording"]), (198, 2));
    assert!(r.passed, "{r:#?}");
}

/// What a left-out bone touches is left out too, with its strand; both strands are one for the solver then.
#[test]
fn a_contact_ties_two_strands() {
    let mut h = hair(50, 40.0, 1.0);
    again(&mut h, "spread", 20, None, &[[2, -1], [2, 4]]);
    let r = of(&h, "spread");
    assert_eq!((r.compared, r.left_out["it touches something outside the recording"]), (196, 4));
    let t = Trace::open(&h.write("spread")).unwrap();
    let one = |n: usize| {
        let s = strands(&Now::new(&t), &t.steps[n]);
        s[2] == s[4]
    };
    assert!(one(20) && !one(19));
}

#[test]
fn nothing_left_to_compare_never_passes() {
    let mut h = hair(3, 40.0, 1.0);
    for n in 0..3 {
        again(&mut h, "nothing", n, None, &[[2, -1], [-1, 4]]);
    }
    let r = of(&h, "nothing");
    assert_eq!((r.compared, r.passed), (0, false));
}

#[test]
fn a_change_counts_from_its_step_on() {
    let mut h = hair(50, 40.0, 1.0);
    let t = Trace::open(&h.write("before")).unwrap();
    let heavy = Body {
        inv_mass: 0.5,
        ..t.bones[1].body()
    };
    again(&mut h, "change", 30, Some(&json!({"bodies": [{"index": 1, "value": bone("Strand A1", &heavy)}]})), &[]);
    let r = of(&h, "change");
    assert!(r.over > 0 && r.worst.iter().all(|w| w.step >= 30), "{r:#?}");
}

#[test]
fn a_joint_we_dont_run_leaves_its_strand_out() {
    let mut h = hair(20, 40.0, 1.0);
    h.head["constraints"][1] = json!({"bodyA": 1, "bodyB": 2, "enabled": true, "type": "hinge"});
    let r = of(&h, "stiff");
    assert_eq!((r.compared, r.left_out["a joint of a kind we don't run"]), (40, 40));
    // The missing joint was in the same batch, and the solver stops for a whole batch at once.
    assert!(r.over == 0 && r.at_other_iterations > 0, "{r:#?}");
}

#[test]
fn other_iterations_dont_excuse_a_wrong_joint() {
    let mut h = hair(60, 40.0, 1.0);
    h.head["constraints"][1] = json!({"bodyA": 1, "bodyB": 2, "enabled": true, "type": "hinge"});
    h.head["constraints"][2]["frameA"]["origin"] = json!([-4.01, 0.0, -1.0]);
    let r = of(&h, "excuse");
    assert!(r.over > 100, "{r:#?}");
}

#[test]
fn bones_never_compared_or_never_moved_are_named() {
    let mut h = hair(50, 40.0, 1.0);
    for n in 0..50 {
        again(&mut h, "named", n, None, &[[2, -1]]);
    }
    let r = of(&h, "named");
    assert!(r.passed && r.verdict.contains("2 bones were never compared"), "{r:#?}");
    assert_eq!(r.never_compared, ["Strand A1", "Strand A2"]);
    assert_eq!(of(&hair(50, 0.0, 0.0), "still").prove_nothing.len(), 4);
}

#[test]
fn an_angular_factor_has_to_be_told() {
    let h = hair_with(100, 40.0, 1.0, [1.0, 0.0, 1.0]);
    let mut t = Trace::open(&h.write("factor")).unwrap();
    assert!(check(&t).over > 0);
    t.set_angular_factor("Strand A1", [1.0, 0.0, 1.0]).unwrap();
    let r = check(&t);
    assert!(r.passed, "{r:#?}");
    assert!(t.set_angular_factor("Nobody", [1.0; 3]).is_err());
}
