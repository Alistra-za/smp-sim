mod common;
use common::hair;
use smp_sim::replay::replay;
use smp_sim::trace::Trace;

#[test]
fn our_own_recording_is_followed_to_the_end() {
    let t = Trace::open(&hair(600, 40.0, 1.0).write("follow")).unwrap();
    let m = replay(&t, 0);
    assert_eq!(m.len(), 600);
    assert_eq!(m.iter().filter(|m| m.restarted).count(), 1);
    let worst = m.iter().map(|m| m.off).fold(0.0, f64::max);
    assert!(worst < 0.01, "{worst}");
    assert_eq!(replay(&t, 100)[0].step, 100);
}

#[test]
fn a_softer_joint_drifts_away() {
    let mut h = hair(300, 40.0, 1.0);
    for axis in 0..3 {
        h.head["constraints"][1]["angular"][axis]["springStiffness"] = serde_json::json!(100.0);
    }
    let m = replay(&Trace::open(&h.write("softer")).unwrap(), 0);
    assert!(m.iter().any(|m| m.off > 0.05), "{:?}", m.iter().map(|m| m.off).fold(0.0, f64::max));
}

/// A teleport or a reset: every body stands elsewhere than its last step left it.
#[test]
fn hair_that_something_else_moved_starts_again_from_there() {
    let mut h = hair(60, 40.0, 1.0);
    let far = hair(60, 80.0, 1.0);
    h.steps.truncate(30);
    h.steps.extend_from_slice(&far.steps[30..]);
    let m = replay(&Trace::open(&h.write("teleport")).unwrap(), 0);
    let again: Vec<usize> = m.iter().filter(|m| m.restarted).map(|m| m.step).collect();
    assert_eq!(again, [0, 30]);
    assert!(m.iter().all(|m| m.off < 0.01));
}

/// The plugin moves a touched bone between steps. That must not put the other strand back too, or its faults stay hidden.
#[test]
fn a_touched_strand_doesnt_restart_the_other_one() {
    let mut h = hair(200, 40.0, 1.0);
    for axis in 0..3 {
        h.head["constraints"][3]["angular"][axis]["springStiffness"] = serde_json::json!(100.0);
    }
    let alone = replay(&Trace::open(&h.write("alone")).unwrap(), 0);
    let t = Trace::open(&h.write("pushed")).unwrap();
    let bodies: Vec<_> = t.bones.iter().map(|b| b.body()).collect();
    for (n, s) in t.steps.iter().enumerate().skip(1) {
        let mut pre = s.pre.clone();
        pre[2].at.pos[1] += 0.05;
        h.steps[n] = common::step_bytes(s.frame, s.offset, &bodies, &pre, &s.post, None, &[[2, -1]]);
    }
    let pushed = replay(&Trace::open(&h.write("pushed")).unwrap(), 0);
    let worst = |m: &[smp_sim::replay::Moment]| m.iter().map(|m| m.off).fold(0.0, f64::max);
    assert!(worst(&alone) > 0.05 && worst(&pushed) > 0.9 * worst(&alone), "{} {}", worst(&alone), worst(&pushed));
    assert_eq!(pushed.iter().filter(|m| m.restarted).count(), 1);
}
