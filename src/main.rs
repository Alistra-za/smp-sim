use smp_sim::against::against;
use smp_sim::animation::Animation;
use smp_sim::build::{build_with, System};
use smp_sim::check::{check, Report, NAMES};
use smp_sim::drive::{drive, places, seen, wind, Act, Motion, Shot, STANDS};
use smp_sim::pattern::shared;
use smp_sim::picture::{poses, sheet, Model, Row};
use smp_sim::place::{add, length, times, Place};
use smp_sim::replay::replay;
use smp_sim::skin::{Sheet, Skin, Spot};
use smp_sim::system::{Solver, Tie};
use smp_sim::trace::Trace;
use smp_sim::tree::{Drawn, Part, Tree};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const HELP: &str = "smp-sim: Skyrim SMP physics without the game, checked against recordings of the plugin

  smp-sim check RECORDING.json [--json] [--angular-factor BONE=1,0,1]
      Every recorded step by itself. Exit code 0: agrees; 1: doesn't, or proves nothing; 2: unreadable.
      The recorder leaves a bone's angular-factor out; name those that aren't 1,1,1.
  smp-sim replay RECORDING.json [--from STEP] [--json]
                 [--nif HAIR.nif --picture OUT.png] [--steps 0,60,120] [--anchor BONE] [--turn DEGREES] [--size PIXELS]
      The hair runs on from STEP, with the forces and the contacts that the recording has. Its own collision is only
      in run. The picture has the plugin's on the left and ours on the right. It shows
      the hair as seen from the bone it hangs on. No pass or fail.
  smp-sim build MESH.nif --skeleton SKELETON.nif --pose SKELETON.hkx --xml PHYSICS.xml
                [--head-part NAME=PART.nif]... [--patterns FOLDER]... [--scale 1.03]
                [--against RECORDING.json] [--json]
      The bones, joints and collision meshes that the plugin makes from these files, without a recording.
      With --against: compared with the ones it did make; exit code 1 when they differ. Hair comes in several meshes; the physics file names each
      by its head part. Name those that this actor wears, the main mesh too;
      leave out the ones for another sex or race.
      --patterns: the folder with <pattern-default> files that the game has for every physics file.
  smp-sim run   MESH.nif, the same files, [--motion stand|run|turn|slow-turn|jump] [--seconds 8] [--fps 60]
                [--animation CLIP.hkx] [--speed UNITS] [--body BODY.nif]... [--iterations 16] [--json]
                [--wind STRENGTH] [--wind-from DEGREES] [--also MESH.nif --xml PHYSICS.xml [--head-part NAME=PART.nif]...]...
                [--picture OUT.png] [--times 1,1.2,1.5] [--anchor BONE] [--turn DEGREES] [--size PIXELS]
      The actor stands for a second, then moves. Long hair and cloaks may still be settling then;
      --motion stand shows how much of it that is. The picture has the hair without physics on the left. The hair touches
      what its own physics file and meshes bring, and what --also adds.
      --also: another piece that the actor wears, such as a cape over a skirt. The --xml and --head-part after it are its own.
      Name the pieces in the order they are put on. The notes tell which of their meshes can touch each other.
      --animation plays one of the game's, over and over; --speed takes the actor straight on, for one that walks or runs.
      --body: the skin under the cloth. The picture shows it, and run tells where it comes through. Once for each mesh,
      such as the body and the boots.
      --wind: 0 to 1 as a weather has it, up to 50 for a raised windStrength; it blows from the start. --wind-from: 0 from ahead, 90 from the actor's right, 180 from behind.";

fn told(r: &Report) {
    println!("{} steps, ended: {}", r.steps, r.ended);
    if r.left_over_bytes > 0 {
        println!("the last step is cut off ({} bytes)", r.left_over_bytes);
    }
    println!("compared: {} bone steps, {} over their limit", r.compared, r.over);
    for (why, n) in &r.left_out {
        println!("left out: {n}, {why}");
    }
    if r.at_other_iterations > 0 {
        println!("{} agree only at another number of solver rounds", r.at_other_iterations);
    }
    if r.flipped > 0 {
        println!("{} agree only after a nudge by one float step", r.flipped);
    }
    for (what, bones) in [("never compared", &r.never_compared), ("prove nothing", &r.prove_nothing)] {
        if !bones.is_empty() {
            println!("{what}: {}", bones.join(", "));
        }
    }
    if r.compared > 0 {
        for (name, w) in NAMES.iter().zip(&r.worst) {
            println!("  {name:<6} worst {:.2e}, limit {:.2e}, step {}, {}", w.error, w.limit, w.step, w.bone);
        }
        let n = r.compared as f64;
        let [a, b] = r.our_error.map(|e| e / n);
        let [c, d] = r.error_without_joints.map(|e| e / n);
        println!("  mean speed error {a:.2e}, without joints {c:.2e}; spin {b:.2e}, without joints {d:.2e}");
    }
    println!("bones that follow the skeleton: worst place {:.2e}", r.followers[0]);
    println!("{}: {}", if r.passed { "PASS" } else { "FAIL" }, r.verdict);
}

/// A mesh with its physics file.
#[derive(Default)]
struct Worn {
    file: PathBuf,
    xml: Option<PathBuf>,
    head_parts: Vec<(String, PathBuf)>,
}

struct Args {
    /// The recording or the mesh, and what --also names.
    worn: Vec<Worn>,
    json: bool,
    from: usize,
    nif: Option<PathBuf>,
    picture: Option<PathBuf>,
    steps: Option<Vec<usize>>,
    anchor: Option<String>,
    turn: f32,
    size: u32,
    factors: Vec<(String, [f32; 3])>,
    skeleton: Option<PathBuf>,
    pose: Option<PathBuf>,
    patterns: Vec<PathBuf>,
    scale: f32,
    against: Option<PathBuf>,
    motion: Option<Motion>,
    speed: Option<f32>,
    wind: Option<f32>,
    wind_from: Option<f32>,
    animation: Option<PathBuf>,
    bodies: Vec<PathBuf>,
    seconds: f32,
    fps: f32,
    iterations: i32,
    times: Option<Vec<f32>>,
}

/// Every option that takes a value, by the commands that know it.
const OPTIONS: [(&str, &[&str]); 5] = [
    ("check", &["--angular-factor"]),
    (
        "replay",
        &["--angular-factor", "--from", "--nif", "--picture", "--steps", "--anchor", "--turn", "--size"],
    ),
    ("files", &["--skeleton", "--pose", "--xml", "--head-part", "--patterns", "--scale"]),
    ("build", &["--against"]),
    (
        "run",
        &[
            "--motion",
            "--speed",
            "--wind",
            "--wind-from",
            "--animation",
            "--also",
            "--body",
            "--seconds",
            "--fps",
            "--iterations",
            "--picture",
            "--times",
            "--anchor",
            "--turn",
            "--size",
        ],
    ),
];

fn args(command: &str, mut it: impl Iterator<Item = String>) -> Result<Args, String> {
    let known = |k: &str| {
        let mine = |c: &str| c == command || c == "files" && (command == "build" || command == "run");
        OPTIONS.iter().any(|(c, o)| mine(c) && o.contains(&k))
    };
    let mut a = Args {
        worn: vec![Worn::default()],
        json: false,
        from: 0,
        nif: None,
        picture: None,
        steps: None,
        anchor: None,
        turn: 60.0,
        size: 360,
        factors: vec![],
        skeleton: None,
        pose: None,
        patterns: vec![],
        scale: 1.0,
        against: None,
        motion: None,
        speed: None,
        wind: None,
        wind_from: None,
        animation: None,
        bodies: vec![],
        seconds: 8.0,
        fps: 60.0,
        iterations: Solver::default().iterations,
        times: None,
    };
    let between = |k: &str, v: &str, low: f32, high: f32| {
        let n = v.trim().parse().ok().filter(|n| (low..=high).contains(n));
        n.ok_or_else(|| format!("{k} is {low} to {high}, not {v}"))
    };
    let number = |v: &str| v.trim().parse::<usize>().map_err(|_| format!("{v} is no step"));
    while let Some(k) = it.next() {
        if k == "--json" {
            a.json = true;
            continue;
        }
        if !k.starts_with("--") {
            if !a.worn[0].file.as_os_str().is_empty() {
                return Err(match command {
                    "run" => format!("{k}: put --also before each further mesh"),
                    _ => format!("one file at a time, not {k} too"),
                });
            }
            a.worn[0].file = k.into();
            continue;
        }
        if !known(&k) {
            return Err(format!("{k} is nothing that {command} knows; see smp-sim help"));
        }
        let v = it.next().ok_or_else(|| format!("{k} needs a value"))?;
        let last = a.worn.len() - 1;
        match k.as_str() {
            "--from" => a.from = number(&v)?,
            "--nif" => a.nif = Some(v.into()),
            "--picture" => a.picture = Some(v.into()),
            "--steps" => a.steps = Some(v.split(',').map(number).collect::<Result<_, _>>()?),
            "--angular-factor" => {
                let bad = || format!("{v}: a bone and three numbers are wanted, BONE=1,0,1");
                let (bone, n) = v.rsplit_once('=').ok_or_else(bad)?;
                let n: Vec<f32> = n.split(',').map(|n| n.trim().parse().map_err(|_| bad())).collect::<Result<_, _>>()?;
                a.factors.push((bone.into(), n.try_into().map_err(|_| bad())?));
            }
            "--anchor" => a.anchor = Some(v),
            "--turn" => a.turn = v.parse().map_err(|_| format!("{v} is no angle"))?,
            "--size" => a.size = v.parse().ok().filter(|s| (16..=2048).contains(s)).ok_or("--size is 16 to 2048")?,
            "--skeleton" => a.skeleton = Some(v.into()),
            "--pose" => a.pose = Some(v.into()),
            "--also" => a.worn.push(Worn {
                file: v.into(),
                ..Worn::default()
            }),
            "--xml" if a.worn[last].xml.is_some() => {
                return Err(format!("--xml {v}: this mesh has one already. That of a further mesh comes after its --also"))
            }
            "--xml" => a.worn[last].xml = Some(v.into()),
            "--head-part" => {
                let (name, nif) = v.split_once('=').ok_or_else(|| format!("{v}: a name and a mesh are wanted, NAME=PART.nif"))?;
                a.worn[last].head_parts.push((name.into(), nif.into()));
            }
            "--patterns" => a.patterns.push(v.into()),
            "--scale" => a.scale = between(&k, &v, 0.1, 10.0)?,
            "--against" => a.against = Some(v.into()),
            "--motion" => {
                let known = Motion::NAMES.iter().find(|m| m.0 == v);
                let known = known.ok_or_else(|| format!("--motion is one of {}", Motion::NAMES.map(|m| m.0).join(", ")))?;
                a.motion = Some(known.1);
            }
            "--speed" => a.speed = Some(between(&k, &v, -2000.0, 2000.0)?),
            // More than a weather has, for whoever turned up the plugin's windStrength.
            "--wind" => a.wind = Some(between(&k, &v, 0.0, 50.0)?),
            "--wind-from" => a.wind_from = Some(between(&k, &v, -360.0, 360.0)?),
            "--animation" => a.animation = Some(v.into()),
            "--body" => a.bodies.push(v.into()),
            "--seconds" => a.seconds = between(&k, &v, 0.0, 600.0)?,
            // From 300 on the plugin simulates nothing at all.
            "--fps" => a.fps = between(&k, &v, 1.0, 299.0)?,
            "--iterations" => a.iterations = between(&k, &v, 1.0, 1000.0)? as i32,
            "--times" => a.times = Some(v.split(',').map(|t| between(&k, t, 0.0, 600.0)).collect::<Result<_, _>>()?),
            _ => return Err(format!("{k} is not known")),
        }
    }
    match a.worn[0].file.as_os_str().is_empty() {
        true => Err("name a recording's .json or a mesh; see smp-sim help".into()),
        false => Ok(a),
    }
}

fn open(a: &Args) -> Result<Trace, String> {
    let mut t = Trace::open(&a.worn[0].file)?;
    a.factors.iter().try_for_each(|(bone, v)| t.set_angular_factor(bone, *v))?;
    Ok(t)
}

fn json(v: &impl serde::Serialize) -> Result<(), String> {
    println!("{}", serde_json::to_string_pretty(v).map_err(|e| e.to_string())?);
    Ok(())
}

fn read(p: &Path) -> Result<Vec<u8>, String> {
    std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))
}

/// By mesh what it is to its physics file, and the physics of all.
fn files(a: &Args) -> Result<(Tree, Vec<Part>, System), String> {
    let skeleton = a.skeleton.as_ref().ok_or("--skeleton is missing: the actor's skeleton_female.nif or skeleton.nif")?;
    let pose = a.pose.as_ref().ok_or("--pose is missing: the .hkx of the same name, which has the rest pose")?;
    let named = |p: &Path, e: String| format!("{}: {e}", p.display());
    let mut tree = Tree::read(&read(skeleton)?, Some(&read(pose)?)).map_err(|e| named(skeleton, e))?;
    let patterns = shared(&a.patterns)?;
    let (mut parts, mut systems) = (vec![], vec![]);
    for (n, w) in a.worn.iter().enumerate() {
        let mut part = tree.merge(&read(&w.file)?).map_err(|e| named(&w.file, e))?;
        let xml = w.xml.as_ref().ok_or_else(|| {
            let of = if a.worn.len() > 1 {
                format!(" for {}", w.file.display())
            } else {
                String::new()
            };
            match &part.physics {
                Some(p) => format!("--xml is missing{of}; the mesh names {p}"),
                None => format!("--xml is missing{of}: the physics file"),
            }
        })?;
        for (name, nif) in &w.head_parts {
            tree.head_part(&mut part, name, &read(nif)?).map_err(|e| named(nif, e))?;
        }
        let system = build_with(&tree, &part, &read(xml)?, &patterns, a.scale).map_err(|e| named(xml, e))?;
        parts.push(part);
        systems.push((called(a, n), system));
    }
    let mut all = System::worn(systems);
    for (n, w) in a.worn.iter().enumerate() {
        let xml = |w: &Worn| w.xml.clone().unwrap_or_default();
        if let Some(k) = (0..n).find(|k| same(&xml(&a.worn[*k]), &xml(w))) {
            all.notes.push(format!(
                "{} and {} have the same physics file. For clothes that is right. Of two head parts the game makes one piece: \
                 give the second with --head-part instead of --also",
                called(a, k),
                called(a, n)
            ));
        }
    }
    Ok((tree, parts, all))
}

/// The mesh's file name, with its number when another has the same.
fn called(a: &Args, n: usize) -> String {
    let name = |w: &Worn| w.file.file_name().unwrap_or(w.file.as_os_str()).to_string_lossy().into_owned();
    let own = name(&a.worn[n]);
    match a.worn.iter().filter(|w| name(w).eq_ignore_ascii_case(&own)).count() {
        1 => own,
        _ => format!("{own} ({})", n + 1),
    }
}

fn built(s: &System, a: &Args) -> Result<bool, String> {
    let compared = match &a.against {
        Some(rec) => Some(against(&Trace::open(rec)?, s)?),
        None => None,
    };
    let ties = |k: fn(&Tie) -> bool| s.ties.iter().filter(|t| k(t)).count();
    let (generic, springs, cones) = (
        ties(|t| matches!(t, Tie::Generic(_))),
        ties(|t| matches!(t, Tie::Spring(_))),
        ties(|t| matches!(t, Tie::Cone(..))),
    );
    let moving = s.bones.iter().filter(|b| b.body.kinematic == 0).count();
    let agrees = compared.as_ref().is_none_or(|c| c.agrees());
    if a.json {
        let bones: Vec<_> = s
            .bones
            .iter()
            .map(|b| {
                serde_json::json!({
                    "name": b.name, "kinematic": b.body.kinematic != 0, "inverseMass": b.body.inv_mass,
                    "inverseInertia": b.body.inv_inertia, "linearDamping": b.body.linear_damping,
                    "angularDamping": b.body.angular_damping, "gravityFactor": b.gravity,
                })
            })
            .collect();
        let meshes = s.meshes.iter().map(|m| {
            serde_json::json!({
                "name": m.name, "tags": m.tags, "canCollideWithTags": m.can_tags, "noCollideWithTags": m.no_tags,
                "perTriangle": m.triangles.is_some(), "margin": m.margin, "penetration": m.penetration,
                "disabled": m.disabled,
            })
        });
        let meshes: Vec<_> = meshes.collect();
        json(&serde_json::json!({
            "bones": bones, "collisionMeshes": meshes, "genericJoints": generic, "stiffSprings": springs, "coneTwists": cones,
            "notes": s.notes, "against": compared, "agrees": compared.as_ref().map(|c| c.agrees()),
        }))?;
        return Ok(agrees);
    }
    println!("{} bones, {moving} of them moved by physics", s.bones.len());
    println!("{generic} joints, {springs} stiff springs, {cones} cone twists");
    for m in &s.meshes {
        let kind = if m.triangles.is_some() {
            "surface"
        } else {
            "points"
        };
        let off = if m.disabled {
            ", switched off by its disable-tag"
        } else {
            ""
        };
        println!("collision mesh {}: its {kind}, tags {}{off}", m.name, m.tags.join(", "));
    }
    s.notes.iter().for_each(|n| println!("note: {n}"));
    if let Some(c) = compared {
        c.worst.iter().for_each(|w| println!("  {:<15} off by {:.1e} at most {}", w.what, w.by, w.at));
        c.wrong.iter().chain(&c.over).for_each(|w| println!("differs: {w}"));
        c.notes.iter().for_each(|n| println!("note: {n}"));
        if c.shuffled {
            println!("note: the recording has the joints in another order, as after a change of clothes");
        }
        println!(
            "{}",
            if agrees {
                "PASS: the same as in the recording"
            } else {
                "FAIL: not the same as in the recording"
            }
        );
    }
    Ok(agrees)
}

fn same(a: &Path, b: &Path) -> bool {
    a.canonicalize().is_ok_and(|a| b.canonicalize().is_ok_and(|b| a == b))
}

/// Whether a mesh is one of those that are worn.
fn worn(a: &Args, file: &Path) -> bool {
    a.worn.iter().any(|w| same(file, &w.file))
}

/// The skin that shows in one moment.
#[derive(serde::Serialize)]
struct Shows {
    time: f32,
    /// Square units.
    area: f32,
    spots: Vec<Spot>,
}

/// Ten times a second from when the actor begins to move.
fn shows(tree: &Tree, parts: &[Part], s: &System, shots: &[Shot], a: &Args) -> Result<Vec<Shows>, String> {
    let named = |file: &Path, e: String| format!("{}: {e}", file.display());
    let drawn = |file: &Path, part: &Part| tree.drawn(part, &read(file)?).map_err(|e| named(file, e));
    let sheets = |file: &Path, all: Vec<Drawn>| -> Result<Vec<Sheet>, String> {
        all.into_iter().map(|d| Sheet::new(d.name, d.shape).map_err(|e| named(file, e))).collect()
    };
    // Shapes that nobody sees are neither skin nor cloth.
    let seen = |all: Vec<Drawn>| -> Vec<Drawn> { all.into_iter().filter(|d| d.unseen.is_none()).collect() };
    let (mut skins, mut cloths) = (vec![], vec![]);
    for (Worn { file, .. }, part) in a.worn.iter().zip(parts) {
        let all = drawn(file, part)?;
        for (d, why) in all.iter().filter_map(|d| Some((d, d.unseen?))) {
            eprintln!("note: {} doesn't count as cloth, the game doesn't show it: {why}", d.name);
        }
        let (own, cloth): (Vec<Drawn>, Vec<Drawn>) = seen(all).into_iter().partition(|d| d.skin);
        cloths.extend(sheets(file, cloth)?);
        let itself = a.bodies.iter().any(|b| same(b, file));
        if itself && own.is_empty() {
            return Err(named(file, "--body: the mesh brings no skin of its own; name the body that it is worn on".into()));
        }
        // Of the outfit itself only the skin is body; of any other mesh all is, as boots are.
        if itself {
            skins.extend(sheets(file, own)?);
        } else if !own.is_empty() {
            let own: Vec<&str> = own.iter().map(|d| &d.name[..]).collect();
            eprintln!(
                "note: the mesh brings its own skin, which doesn't count as cloth: {}. The game may draw that in place of",
                own.join(", ")
            );
            eprintln!("      --body; name the mesh itself there to look at its own");
        }
    }
    if cloths.is_empty() {
        return Err(named(&a.worn[0].file, "--body: the mesh has no cloth that the game shows".into()));
    }
    for body in a.bodies.iter().filter(|b| !worn(a, b)) {
        // It follows the skeleton, not bones that a piece brings under the same names.
        let more = sheets(body, seen(drawn(body, &Part::default())?))?;
        if more.is_empty() {
            return Err(named(body, "--body: it has nothing that the game shows".into()));
        }
        skins.extend(more);
    }
    let rest: Vec<Place> = (0..tree.nodes.len()).map(|n| tree.place(n, a.scale)).collect();
    let skin = Skin::new(skins, cloths, &rest)?;
    let every = (a.fps / 10.0).round().max(1.0) as usize;
    let from = (STANDS * a.fps).round() as usize;
    let looked = shots.iter().skip(from).step_by(every).map(|shot| {
        let spots = skin.through(tree, &places(tree, s, a.scale, shot, true), &shot.actor);
        Shows {
            time: shot.time,
            area: spots.iter().fold(0.0, |a, s| a + s.area),
            spots,
        }
    });
    Ok(looked.collect())
}

/// Going from the rest pose into an animation in a moment throws the cloth about, so the first second doesn't count here.
fn tell_skin(all: &[Shows]) {
    const FROM: f32 = STANDS + 1.0;
    let all: Vec<&Shows> = all.iter().filter(|s| s.time > FROM - 0.01).collect();
    let (Some(last), Some(worst)) = (all.last(), all.iter().max_by(|a, b| a.area.total_cmp(&b.area))) else {
        println!("no skin was looked for: it ran for less than {FROM} s");
        return;
    };
    let mean = all.iter().map(|s| s.area).sum::<f32>() / all.len() as f32;
    let some = all.iter().filter(|s| s.area > 0.0).count();
    println!(
        "skin through cloth, from {FROM} s on: {mean:.1} square units on average, some in {some} of {} moments",
        all.len()
    );
    for (what, s) in [("the worst", worst), ("at the end", last)] {
        println!("{what}, {:.2} s: {:.1} square units in {} spots", s.time, s.area, s.spots.len());
        for s in s.spots.iter().take(8) {
            let [x, y, z] = s.at;
            println!(
                "  {:>6.1} square units, {:.2} deep, {} {}, through {}, at right {x:.0}, ahead {y:.0}, up {z:.0}",
                s.area, s.deepest, s.bone, s.facing, s.cloth
            );
        }
        if s.spots.len() > 8 {
            println!("  and {} smaller ones", s.spots.len() - 8);
        }
    }
}

fn ran(tree: &Tree, parts: &[Part], s: &System, shots: &[Shot], a: &Args) -> Result<(), String> {
    #[derive(serde::Serialize)]
    struct Went<'a> {
        /// Only with --also.
        #[serde(skip_serializing_if = "str::is_empty")]
        piece: &'a str,
        bone: &'a str,
        /// From where the animation alone would have it, in units.
        farthest: f32,
        at: f32,
        at_the_end: f32,
        /// Units per second.
        fastest: f32,
        speed_at_the_end: f32,
        /// Seconds.
        touched_for: f32,
    }
    let off = |s: &Shot, i: usize| length(add(s.nodes[i].pos, times(s.animated[i].pos, -1.0)));
    let last = shots.last().ok_or("nothing ran")?;
    let moving = s.pieces.iter().flat_map(|p| p.bones.clone().map(move |i| (p, i)));
    let went = moving.filter(|(_, i)| s.bones[*i].body.kinematic == 0).map(|(p, i)| {
        let far = shots.iter().max_by(|x, y| off(x, i).total_cmp(&off(y, i))).unwrap_or(last);
        Went {
            piece: &p.name,
            bone: &s.bones[i].name,
            farthest: off(far, i),
            at: far.time,
            at_the_end: off(last, i),
            fastest: shots.iter().map(|s| s.speed[i]).fold(0.0, f32::max),
            speed_at_the_end: last.speed[i],
            touched_for: shots.iter().map(|s| s.touched[i]).sum(),
        }
    });
    let went: Vec<Went> = went.collect();
    let skin = (!a.bodies.is_empty()).then(|| shows(tree, parts, s, shots, a)).transpose()?;
    if a.json {
        json(&serde_json::json!({"bones": went, "skinThroughCloth": skin, "notes": s.notes}))?;
    } else {
        println!("{:.2} s in {} frames", last.time, shots.len() - 1);
        println!(
            "{:<28} {:>9} {:>7} {:>11} {:>8} {:>13} {:>8}",
            "bone", "farthest", "at", "at the end", "fastest", "speed at end", "touched"
        );
        let mut piece = "";
        for w in &went {
            if w.piece != piece {
                piece = w.piece;
                println!("{piece}");
            }
            println!(
                "{:<28} {:>7.2} u {:>5.2} s {:>9.2} u {:>8.1} {:>13.2} {:>6.2} s",
                w.bone, w.farthest, w.at, w.at_the_end, w.fastest, w.speed_at_the_end, w.touched_for
            );
        }
        skin.iter().for_each(|s| tell_skin(s));
        s.notes.iter().for_each(|n| println!("note: {n}"));
    }
    let Some(out) = &a.picture else { return Ok(()) };
    let meshes = a.worn.iter().map(|w| read(&w.file)).collect::<Result<Vec<_>, _>>()?;
    let bodies = a.bodies.iter().filter(|b| !worn(a, b)).map(|b| read(b)).collect::<Result<Vec<_>, _>>()?;
    let mut m = Model::load(&meshes, &bodies, &std::env::temp_dir().join("smp-sim-shaders"))?;
    m.room = 1.8;
    let bones = s.pieces.iter().enumerate().flat_map(|(n, p)| s.bones[p.bones.clone()].iter().map(move |b| (n, b)));
    m.look_at(bones.filter(|(_, b)| b.body.kinematic == 0).map(|(n, b)| (n, &b.name[..])));
    // The bone that most joints hang on, of those the first mesh can draw.
    let anchor = match &a.anchor {
        Some(name) => {
            let found = s.bones.iter().position(|b| b.name.eq_ignore_ascii_case(name));
            Some(found.ok_or_else(|| format!("--anchor: the physics has no bone {name}"))?)
        }
        // A bone that the animation turns would turn the whole picture.
        None if a.animation.is_some() => None,
        None => (s.pieces[0].bones.clone())
            .filter(|i| s.bones[*i].body.kinematic != 0 && m.has(&s.bones[*i].name))
            .max_by_key(|i| s.ties.iter().filter(|t| t.ends().contains(i)).count()),
    };
    if anchor.is_none() && a.animation.is_none() {
        return Err("no bone of the physics that stays with the skeleton is in this mesh; see --anchor".into());
    }
    let anchor = anchor.map(|i| &s.bones[i]);
    let end = last.time;
    let moments = a.times.clone().unwrap_or_else(|| {
        // What happens in each motion happens in these.
        let mut t = vec![1.0, 1.2, 1.5, 3.1, end];
        t.retain(|t| *t <= end);
        t
    });
    // Of the bones that physics moves, where the animation has them, as the actor sees it.
    let middle = |shot: &Shot| -> [f32; 3] {
        let me = shot.actor.inverse();
        let mine = s.bones.iter().zip(&shot.animated).filter(|(b, _)| b.body.kinematic == 0);
        let all: Vec<[f32; 3]> = mine.map(|(_, n)| me.then(n).pos).collect();
        times(all.iter().fold([0.0; 3], |a, p| add(a, *p)), 1.0 / (all.len().max(1) as f32 * a.scale))
    };
    let mut rows = vec![];
    for t in moments {
        let shot = shots.get((t * a.fps).round() as usize).ok_or_else(|| format!("no {t} s: it ran for {end:.2} s"))?;
        let from = anchor.map(|b| b.node);
        let mut both = [false, true].map(|physics| {
            parts
                .iter()
                .chain([&Part::default()])
                .map(|p| seen(tree, p, s, a.scale, shot, physics, from))
                .collect::<Vec<_>>()
        });
        if anchor.is_none() {
            // The camera stays where the mesh is at rest, so the actor is moved to keep it there.
            let (was, now) = (middle(&shots[0]), middle(shot));
            for m in both.iter_mut().flatten().flat_map(|p| p.values_mut()) {
                (0..3).for_each(|k| m[k][3] += was[k] - now[k]);
            }
        }
        let [left, right] = both;
        rows.push(Row {
            left,
            right,
            label: format!("{:.2} s", shot.time),
        });
    }
    sheet(&mut m, &rows, anchor.map_or("", |b| &b.name), a.turn, a.size, out)?;
    m.notes.iter().for_each(|n| eprintln!("note: {n}"));
    eprintln!("{}", out.display());
    Ok(())
}

fn picture(t: &Trace, a: &Args, moments: &[smp_sim::replay::Moment], nif: &Path, out: &Path) -> Result<(), String> {
    let mut m = Model::load(&[read(nif)?], &[], &std::env::temp_dir().join("smp-sim-shaders"))?;
    // The follower that most joints hang on.
    let hangs = |i: usize| t.links.iter().filter(|l| l.a == i || l.b == i).count();
    let anchor = match &a.anchor {
        Some(name) => {
            let found = t.bones.iter().position(|b| b.node().eq_ignore_ascii_case(name));
            Some(found.ok_or_else(|| format!("--anchor: the recording has no bone {name}"))?)
        }
        None => (0..t.bones.len())
            .filter(|i| t.bones[*i].kinematic && m.has(t.bones[*i].node()))
            .max_by_key(|i| hangs(*i)),
    };
    let anchor = anchor.ok_or("no bone of the recording that stays with the skeleton is in this mesh; see --anchor")?;
    let steps = a.steps.clone().unwrap_or_else(|| {
        let last = moments.len() - 1;
        (0..5).map(|i| a.from + i * last / 4).collect()
    });
    let mut rows = vec![];
    for s in steps {
        let at = s.checked_sub(a.from).and_then(|n| moments.get(n)).ok_or_else(|| format!("no step {s}"))?;
        rows.push(Row {
            left: vec![poses(t, &t.steps[s].post, anchor)],
            right: vec![poses(t, &at.ours, anchor)],
            label: format!("{:.2} s  off {:.4} u", at.time, at.off),
        });
    }
    sheet(&mut m, &rows, t.bones[anchor].node(), a.turn, a.size, out)?;
    m.notes.iter().for_each(|n| eprintln!("note: {n}"));
    eprintln!("note: a bone with a centerOfMassTransform is drawn at its centre of mass, on both sides");
    let missing: Vec<&str> = t.bones.iter().filter(|b| !b.kinematic && !m.has(b.node())).map(|b| b.node()).collect();
    if !missing.is_empty() {
        eprintln!("note: not in this mesh: {}", missing.join(", "));
    }
    eprintln!("{}", out.display());
    Ok(())
}

fn run() -> Result<bool, String> {
    let mut it = std::env::args().skip(1);
    let command = it.next().unwrap_or_default();
    match command.as_str() {
        "check" => {
            let a = args(&command, it)?;
            let r = check(&open(&a)?);
            match a.json {
                true => json(&r)?,
                false => told(&r),
            }
            Ok(r.passed)
        }
        "replay" => {
            let a = args(&command, it)?;
            let t = open(&a)?;
            let moments = replay(&t, a.from);
            let Some(last) = moments.last() else {
                return Err(format!("no step {}", a.from));
            };
            if a.json {
                json(&moments)?;
            } else {
                let worst = moments.iter().max_by(|a, b| a.off.total_cmp(&b.off)).unwrap_or(last);
                println!("{} steps, {:.2} s", moments.len(), last.time);
                println!("worst: {:.4} units off at step {} ({})", worst.off, worst.step, worst.bone);
                println!("at the end: {:.4} units off ({})", last.off, last.bone);
                println!("put back onto the recording {} times", moments.iter().skip(1).filter(|m| m.restarted).count());
            }
            match (&a.nif, &a.picture) {
                (Some(nif), Some(out)) => picture(&t, &a, &moments, nif, out)?,
                (None, None) => {}
                _ => return Err("a picture needs both --nif and --picture".into()),
            }
            Ok(true)
        }
        "build" => {
            let a = args(&command, it)?;
            let (_, _, s) = files(&a)?;
            built(&s, &a)
        }
        "run" => {
            let a = args(&command, it)?;
            let (tree, parts, s) = files(&a)?;
            let animation = match (&a.animation, &a.pose) {
                (Some(file), Some(pose)) => {
                    let read = Animation::read(&read(file)?, &read(pose)?, &tree);
                    Some(read.map_err(|e| format!("{}: {e}", file.display()))?)
                }
                _ => None,
            };
            let motion = match (a.motion, a.speed) {
                (Some(_), Some(_)) => return Err("--motion or --speed, not both".into()),
                (Some(m), None) => m,
                (None, Some(speed)) => Motion::Ahead(speed),
                (None, None) if animation.is_some() => Motion::Stand,
                (None, None) => Motion::Turn,
            };
            if a.wind_from.is_some() && a.wind.is_none() {
                return Err("--wind-from needs --wind, how strong it is".into());
            }
            let act = Act {
                motion,
                animation: animation.as_ref(),
                wind: wind(a.wind.unwrap_or(0.0), a.wind_from.unwrap_or(0.0)),
            };
            let solver = Solver {
                iterations: a.iterations,
                ..Solver::default()
            };
            let shots = drive(&tree, &s, a.scale, &solver, act, a.seconds, a.fps)?;
            ran(&tree, &parts, &s, &shots, &a)?;
            Ok(true)
        }
        "" | "help" | "--help" | "-h" => {
            println!("{HELP}");
            Ok(true)
        }
        other => Err(format!("{other} is not known; see smp-sim help")),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("{e}");
            ExitCode::from(2)
        }
    }
}
