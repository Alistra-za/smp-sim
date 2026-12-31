//! Draws a mesh with its bones where a recording or our world has them, through Tessalith's `render3d`, without a window.
use crate::place::{matrix, Poses};
use crate::system::{Frame, State};
use crate::trace::Trace;
use nif::graph::{mul, world, Mat3x4};
use nif::header::Header;
use nif::motion::Pose;
use nif::net::read_net;
use render3d::places::Rig;
use render3d::scene::{Background, Camera, Scene, AUTO_DISTANCE};
use render3d::Renderer;
use std::collections::{BTreeSet, HashMap};
use std::path::Path;

pub struct Row {
    /// By mesh, as `Model::load` got them. One more is for all the bodies.
    pub left: Vec<Poses>,
    pub right: Vec<Poses>,
    /// Digits, spaces and the letters of "time off by s u".
    pub label: String,
}

/// Of a turn and a move, without scale.
fn inverse(m: &Mat3x4) -> Mat3x4 {
    std::array::from_fn(|i| {
        let along = -(0..3).map(|k| m[k][i] * m[k][3]).sum::<f32>();
        [m[0][i], m[1][i], m[2][i], along]
    })
}

/// The bones of one moment, seen from bone `from`.
pub fn poses(t: &Trace, states: &[State], from: usize) -> Poses {
    let back = inverse(&matrix(&states[from].at));
    let of = |(b, s): (&crate::trace::Bone, &State)| (b.node().to_string(), mul(&back, &matrix(&s.at)));
    t.bones.iter().zip(states).map(of).collect()
}

struct Side {
    rig: Rig,
    nodes: HashMap<String, u32>,
}

pub struct Model {
    renderer: Renderer,
    /// The meshes, and the bodies they are worn on.
    sides: Vec<Side>,
    /// What the pictures don't show rightly.
    pub notes: Vec<String>,
    /// How far the camera stands off, by what the mesh at rest needs. More for hair that swings far.
    pub room: f32,
    /// What the camera looks at, when that isn't the whole mesh: the middle and how far it reaches.
    focus: Option<([f32; 3], f32)>,
}

/// Each further mesh's shapes are numbered so much higher, past the blocks of any mesh.
const NEXT: u32 = 1 << 24;

fn side(nif: &[u8]) -> Result<(render3d::parse::ParsedNif, Side), String> {
    let h = Header::parse(nif).map_err(|e| e.to_string())?;
    let parsed = render3d::parse(nif);
    let rig = Rig::new(&h, nif, &parsed);
    let name = |n: &u32| {
        let net = read_net(&h, nif, *n as usize).ok()?;
        Some((String::from_utf8_lossy(h.string(net.name)?).into_owned(), *n))
    };
    let nodes = rig.graph.local.keys().filter_map(name).collect();
    Ok((parsed, Side { rig, nodes }))
}

/// A texture of one dot, as a .dds of 32 bits a dot.
fn dot(colour: [u8; 4]) -> Vec<u8> {
    let mut n = [0u32; 32];
    // The magic, the header's length, what it holds, height, width, pitch.
    n[..6].copy_from_slice(&[0x2053_4444, 124, 0x100f, 1, 1, 4]);
    // The format: its length, colours and alpha, no name, 32 bits, and where red, green, blue and alpha are.
    n[19..27].copy_from_slice(&[32, 0x41, 0, 32, 0xff, 0xff00, 0xff_0000, 0xff00_0000]);
    n[27] = 0x1000;
    n.iter().flat_map(|v| v.to_le_bytes()).chain(colour).collect()
}

impl Model {
    /// `bodies`: to draw with the meshes that are worn, in the colour of skin.
    pub fn load(worn: &[Vec<u8>], bodies: &[Vec<u8>], cache: &Path) -> Result<Model, String> {
        let (first, more) = worn.split_first().ok_or("no mesh to draw")?;
        let (mut parsed, side) = side(first)?;
        let mut sides = vec![side];
        let own = |s: &render3d::parse::ParsedShape| s.material.shader_type == crate::tree::SKIN;
        let skin = |s: &render3d::parse::ParsedShape| Some(s.material.slots.first()?.norm.to_string());
        let mut skins: Vec<String> = parsed.shapes.iter().filter(|s| own(s)).filter_map(skin).collect();
        for (n, nif) in more.iter().chain(bodies).enumerate() {
            let (other, side) = self::side(nif)?;
            sides.push(side);
            let body = n >= more.len();
            if !body {
                parsed.skipped.extend(other.skipped);
            }
            for mut e in other.effects.into_iter().filter(|_| !body) {
                e.id.0 += (sides.len() as u32 - 1) * NEXT;
                parsed.effects.push(e);
            }
            for mut s in other.shapes {
                s.id.0 += (sides.len() as u32 - 1) * NEXT;
                skins.extend(skin(&s).filter(|_| body || own(&s)));
                parsed.shapes.push(s);
            }
        }
        let mut renderer = Renderer::new(cache.to_path_buf())?;
        renderer.set_missing_texture(Some([150, 120, 95, 255]));
        let rep = renderer.load_parsed_sync(&parsed, &|path| skins.iter().any(|s| s == path).then(|| dot([110, 104, 100, 255])));
        if let Some(e) = rep.errors.iter().chain(&rep.compile_errors).next() {
            return Err(e.clone());
        }
        if rep.shapes == 0 {
            return Err("the mesh has nothing to draw".into());
        }
        let notes = sides.iter().flat_map(|s| &s.rig.notes).chain(parsed.skipped.iter().map(|s| &s.1));
        Ok(Model {
            renderer,
            notes: notes.cloned().collect(),
            room: 1.15,
            focus: None,
            sides,
        })
    }

    /// Looks at these nodes, each with the number of its mesh. Some hair meshes hold a plate for the ground that would make
    /// the hair a speck.
    pub fn look_at<'a>(&mut self, nodes: impl Iterator<Item = (usize, &'a str)>) {
        // Hair reaches further than its last bone.
        const PAST: f32 = 12.0;
        let at: Vec<[f32; 3]> = nodes.filter_map(|(mesh, n)| self.rest(mesh, n)).map(|m| m.map(|r| r[3])).collect();
        let edge = |k: usize, pick: fn(f32, f32) -> f32| at.iter().map(|p| p[k]).reduce(pick);
        let middle = std::array::from_fn(|k| (edge(k, f32::min).unwrap_or(0.0) + edge(k, f32::max).unwrap_or(0.0)) / 2.0);
        let far = |p: &[f32; 3]| (0..3).map(|k| (p[k] - middle[k]).powi(2)).sum::<f32>().sqrt();
        let radius = PAST + at.iter().map(far).fold(0.0, f32::max);
        let whole = self.renderer.bounds().map_or(0.0, |b| b.1);
        self.focus = (!at.is_empty() && radius < whole).then_some((middle, radius));
    }

    pub fn has(&self, node: &str) -> bool {
        self.sides[0].nodes.contains_key(node)
    }

    /// Every node of the first mesh where the file has it, seen from `anchor`.
    pub fn at_rest(&self, anchor: &str) -> Option<Poses> {
        let back = inverse(&self.rest(0, anchor)?);
        let of = |n: &String| Some((n.clone(), mul(&back, &self.rest(0, n)?)));
        self.sides[0].nodes.keys().map(of).collect()
    }

    fn rest(&self, mesh: usize, node: &str) -> Option<Mat3x4> {
        let Side { rig, nodes } = &self.sides[mesh];
        let n = nodes.get(node)?;
        Some(world(&rig.graph, *n, rig.graph.local.get(n)?))
    }

    /// `p`: by mesh; those past the end go by the last. `anchor`: the bone that `p` is seen from. It stays where the first
    /// mesh that knows it has it. Empty: the actor's own place. `turn`: the camera's, in degrees; 0 looks at the face.
    pub fn draw(&mut self, p: &[Poses], anchor: &str, turn: f32, size: u32) -> Result<Vec<u8>, String> {
        let base = match anchor {
            "" => matrix(&Frame::default()),
            _ => (0..self.sides.len())
                .find_map(|k| self.rest(k, anchor))
                .ok_or_else(|| format!("the mesh has no node {anchor}"))?,
        };
        let mut places = vec![];
        for (k, Side { rig, nodes }) in self.sides.iter().enumerate() {
            let mut graph = rig.graph.clone();
            for (name, at) in p.get(k).or(p.last()).into_iter().flatten().filter(|(n, _)| k > 0 || *n != anchor) {
                if let Some(n) = nodes.get(name) {
                    // From here it stands by itself, and what hangs on it follows.
                    graph.parent.remove(n);
                    graph.local.insert(*n, mul(&base, at));
                }
            }
            let mut all = rig.places(&Pose {
                graph,
                hidden: BTreeSet::new(),
            });
            all.iter_mut().for_each(|p| p.id.0 += k as u32 * NEXT);
            places.append(&mut all);
        }
        // The camera stays with the mesh at rest, so that rows can be compared.
        self.renderer.clear_places();
        let (target, radius) = self.focus.or(self.renderer.bounds()).ok_or("the mesh has no size")?;
        self.renderer.set_places(&places);
        let mut scene = Scene::neutral();
        scene.background = Background::grey(0.45);
        scene.sun_brightness = 3.0;
        scene.ambient6.iter_mut().flatten().for_each(|v| *v *= 3.0);
        scene.camera = Camera::Orbit {
            target,
            yaw: std::f32::consts::PI + turn.to_radians(),
            pitch: 0.1,
            distance: radius * AUTO_DISTANCE * self.room,
        };
        self.renderer.render(&scene, size, size)
    }
}

const GAP: usize = 4;
const HEAD: usize = 22;

/// The letters the labels use, 3 wide and 5 high, a row per number.
fn glyph(c: char) -> [u8; 5] {
    match c {
        '0' => [7, 5, 5, 5, 7],
        '1' => [2, 6, 2, 2, 7],
        '2' => [7, 1, 7, 4, 7],
        '3' => [7, 1, 7, 1, 7],
        '4' => [5, 5, 7, 1, 1],
        '5' => [7, 4, 7, 1, 7],
        '6' => [7, 4, 7, 5, 7],
        '7' => [7, 1, 1, 2, 2],
        '8' => [7, 5, 7, 5, 7],
        '9' => [7, 5, 7, 1, 7],
        '.' => [0, 0, 0, 0, 2],
        's' => [0, 7, 6, 3, 7],
        'o' => [0, 7, 5, 5, 7],
        'f' => [3, 2, 7, 2, 2],
        'u' => [0, 5, 5, 5, 7],
        'n' => [0, 7, 5, 5, 5],
        't' => [2, 7, 2, 2, 3],
        _ => [0; 5],
    }
}

fn write(px: &mut [u8], width: usize, (x, y): (usize, usize), text: &str) {
    const BIG: usize = 3;
    for (n, c) in text.chars().enumerate() {
        for (row, bits) in glyph(c).into_iter().enumerate() {
            for col in (0..3).filter(|c| bits >> (2 - c) & 1 == 1) {
                for (dx, dy) in (0..BIG).flat_map(|a| (0..BIG).map(move |b| (a, b))) {
                    let (px_x, px_y) = (x + (n * 4 + col) * BIG + dx, y + row * BIG + dy);
                    let at = 4 * (px_y * width + px_x);
                    if px_x < width && at + 4 <= px.len() {
                        px[at..at + 4].fill(255);
                    }
                }
            }
        }
    }
}

/// One picture: a row per moment, the recording on the left and ours on the right.
pub fn sheet(m: &mut Model, rows: &[Row], anchor: &str, turn: f32, size: u32, out: &Path) -> Result<(), String> {
    let s = size as usize;
    let (width, line) = (2 * s + GAP, s + HEAD);
    let mut px = vec![0u8; 4 * width * line * rows.len()];
    px.chunks_exact_mut(4).for_each(|p| p[3] = 255);
    for (n, row) in rows.iter().enumerate() {
        for (side, poses) in [&row.left, &row.right].into_iter().enumerate() {
            let one = m.draw(poses, anchor, turn, size)?;
            for (y, from) in one.chunks_exact(4 * s).enumerate() {
                let at = 4 * ((n * line + HEAD + y) * width + side * (s + GAP));
                px[at..at + 4 * s].copy_from_slice(from);
            }
        }
        write(&mut px, width, (4, n * line + 3), &row.label);
    }
    let file = std::fs::File::create(out).map_err(|e| format!("{}: {e}", out.display()))?;
    let mut e = png::Encoder::new(std::io::BufWriter::new(file), width as u32, (line * rows.len()) as u32);
    e.set_color(png::ColorType::Rgba);
    e.set_depth(png::BitDepth::Eight);
    let mut e = e.write_header().map_err(|e| e.to_string())?;
    e.write_image_data(&px).map_err(|e| e.to_string())
}
