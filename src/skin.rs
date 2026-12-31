//! Where a body's skin comes through the cloth over it.
use crate::place::{add, length, times, turned, Place, V3};
use crate::system::Frame;
use crate::touch::{Point, SkinBone};
use crate::tree::{Shape, Tree};
use std::collections::{HashMap, HashSet};

/// Skin counts as through when the cloth lies at most so deep below it, in units. A thigh is about 15 thick.
const DEEP: f32 = 10.0;
/// Cloth at most so far over it hides it.
const COVER: f32 = 10.0;
/// Where the body is cut open behind the skin, as in many outfits that bring their own, cloth counts only so near under it.
/// Further down an open neck or wrist would see cloth far off.
const OPEN: f32 = 5.0;
/// Cloth that the way into the body only grazes is not under that skin: a sole would see the cloth at the knee.
const GRAZES: f32 = 0.3;
/// Further than any body is thick.
const FAR: f32 = 60.0;
/// Skin with other skin so close before it is a fold or lies inside the body.
const FOLD: f32 = 1.0;

fn less(a: V3, b: V3) -> V3 {
    add(a, times(b, -1.0))
}

fn dot(a: V3, b: V3) -> f32 {
    (0..3).map(|i| a[i] * b[i]).sum()
}

fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// A skinned mesh that is seen.
pub struct Sheet {
    pub name: String,
    nodes: Vec<usize>,
    bones: Vec<SkinBone>,
    points: Vec<Point>,
    triangles: Vec<[u32; 3]>,
}

impl Sheet {
    pub fn new(name: String, shape: Shape) -> Result<Sheet, String> {
        let s = shape.touch.map_err(|e| format!("{name}: {e}"))?;
        if s.bones.len() != shape.nodes.len() {
            return Err(format!("{name}: a bone of its skin isn't there"));
        }
        if s.triangles.as_flattened().iter().any(|p| *p as usize >= s.points.len()) {
            return Err(format!("{name}: a triangle names a point that isn't there"));
        }
        Ok(Sheet {
            name,
            nodes: shape.nodes,
            bones: s.bones,
            points: s.points,
            triangles: s.triangles,
        })
    }

    /// `places`: every node's.
    fn bent(&self, places: &[Place]) -> Vec<V3> {
        let bone = |(n, b): (&usize, &SkinBone)| {
            places[*n].then(&Place {
                at: b.to_bone,
                scale: b.scale,
            })
        };
        let bones: Vec<Place> = self.nodes.iter().zip(&self.bones).map(bone).collect();
        let point = |p: &Point| {
            let all: f32 = p.weights.iter().sum();
            let one = |(b, w): (&u32, &f32)| {
                let b = &bones[*b as usize];
                times(add(b.at.pos, turned(b.at.rot, times(p.pos, b.scale))), *w)
            };
            let sum = p.bones.iter().zip(&p.weights).filter(|(_, w)| **w != 0.0).map(one).fold([0.0; 3], add);
            times(sum, 1.0 / all)
        };
        self.points.iter().map(point).collect()
    }
}

/// Twice the area long.
fn across(t: &[V3; 3]) -> V3 {
    cross(less(t[1], t[0]), less(t[2], t[0]))
}

/// Triangles in boxes, for rays.
struct Soup {
    triangles: Vec<[V3; 3]>,
    /// By place in `order`: the box and either two more boxes or a stretch of `order`.
    boxes: Vec<([V3; 2], usize, usize, bool)>,
    order: Vec<u32>,
}

impl Soup {
    fn new(triangles: Vec<[V3; 3]>) -> Soup {
        let mut s = Soup {
            order: (0..triangles.len() as u32).collect(),
            boxes: vec![],
            triangles,
        };
        if !s.order.is_empty() {
            s.split(0, s.order.len());
        }
        s
    }

    fn split(&mut self, from: usize, to: usize) -> usize {
        let edge = |pick: fn(f32, f32) -> f32, start: f32| {
            let all = self.order[from..to].iter().flat_map(|t| self.triangles[*t as usize]);
            all.fold([start; 3], |a, p| std::array::from_fn(|k| pick(a[k], p[k])))
        };
        let (low, high) = (edge(f32::min, f32::INFINITY), edge(f32::max, f32::NEG_INFINITY));
        let at = self.boxes.len();
        self.boxes.push(([low, high], from, to, true));
        if to - from > 4 {
            let k = (0..3).max_by(|a, b| (high[*a] - low[*a]).total_cmp(&(high[*b] - low[*b]))).unwrap_or(0);
            let middle = (from + to) / 2;
            let along = |t: &u32| self.triangles[*t as usize].iter().map(|p| p[k]).sum::<f32>();
            let mut part = self.order[from..to].to_vec();
            part.sort_by(|a, b| along(a).total_cmp(&along(b)));
            self.order[from..to].copy_from_slice(&part);
            let (a, b) = (self.split(from, middle), self.split(middle, to));
            self.boxes[at] = ([low, high], a, b, false);
        }
        at
    }

    /// The first triangle on the way from `from` along `way`, 1 long, and how far it is. `counts`: by its number.
    fn hit(&self, from: V3, way: V3, most: f32, mut counts: impl FnMut(f32, usize) -> bool) -> Option<(f32, usize)> {
        let mut best: Option<(f32, usize)> = None;
        let mut todo = vec![0];
        while let Some(b) = todo.pop() {
            let Some(([low, high], x, y, leaf)) = self.boxes.get(b).copied() else {
                continue;
            };
            let end = best.map_or(most, |b| b.0);
            let (mut near, mut far) = (0.0f32, end);
            for k in 0..3 {
                if way[k] == 0.0 {
                    // Along the box: in it all the way or never.
                    far = if (low[k]..=high[k]).contains(&from[k]) {
                        far
                    } else {
                        -1.0
                    };
                    continue;
                }
                let (a, b) = ((low[k] - from[k]) / way[k], (high[k] - from[k]) / way[k]);
                near = near.max(a.min(b));
                far = far.min(a.max(b));
            }
            // A flat box may lose its last bit.
            if near > far + 1e-3 {
                continue;
            }
            if !leaf {
                todo.extend([x, y]);
                continue;
            }
            for t in self.order[x..y].iter().map(|t| *t as usize) {
                if let Some(d) = meets(from, way, &self.triangles[t]).filter(|d| best.map_or(*d <= most, |b| *d < b.0)) {
                    if counts(d, t) {
                        best = Some((d, t));
                    }
                }
            }
        }
        best
    }
}

/// Where a way goes into the body, -1, and out of it, 1, in order. `ways`: the body's own, by triangle.
fn crossings(body: &Soup, ways: &[V3], from: V3, way: V3, counts: impl Fn(usize) -> bool) -> Vec<(f32, f32)> {
    let mut all = vec![];
    body.hit(from, way, FAR, |d, t| {
        if counts(t) {
            all.push((d, dot(ways[t], way).signum()));
        }
        false
    });
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    // On an edge both its triangles are met.
    all.dedup_by(|b, a| a.1 == b.1 && b.0 - a.0 < 1e-3);
    all
}

/// How far along `way` the triangle is (Möller and Trumbore). A little past its edges counts, or rays slip through seams.
fn meets(from: V3, way: V3, t: &[V3; 3]) -> Option<f32> {
    let (a, b) = (less(t[1], t[0]), less(t[2], t[0]));
    let p = cross(way, b);
    let det = dot(a, p);
    if det.abs() < 1e-12 {
        return None;
    }
    let s = less(from, t[0]);
    let u = dot(s, p) / det;
    let q = cross(s, a);
    let v = dot(way, q) / det;
    let d = dot(b, q) / det;
    const EDGE: f32 = 1e-4;
    (u >= -EDGE && v >= -EDGE && u + v <= 1.0 + EDGE && d >= 0.0).then_some(d)
}

/// Skin in one piece that stands out of the cloth.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Spot {
    /// In square units. A hand's palm is about 40.
    pub area: f32,
    /// How far it stands out at most, in units, and where that is as the actor sees it: right, ahead, up.
    pub deepest: f32,
    pub at: V3,
    /// The bone that holds that skin most, and where it looks.
    pub bone: String,
    pub facing: &'static str,
    /// The cloth it comes through.
    pub cloth: String,
}

pub struct Skin {
    body: Vec<Sheet>,
    cloth: Vec<Sheet>,
    /// By sheet of the body and its points: seams have points twice, here they are one.
    one: Vec<Vec<usize>>,
    /// Of each, a sheet and a point of it.
    first: Vec<(usize, usize)>,
    triangles: Vec<[usize; 3]>,
    /// By point: its triangles.
    around: Vec<Vec<usize>>,
    /// By triangle of all cloth: 1 when it looks away from the body as the mesh is worn at rest, -1 when towards it.
    out: Vec<f32>,
}

impl Skin {
    /// `rest`: every node's place in the rest pose, where the cloth lies on the body as it was made to.
    pub fn new(body: Vec<Sheet>, cloth: Vec<Sheet>, rest: &[Place]) -> Result<Skin, String> {
        for (what, s) in [("the body", &body), ("the cloth", &cloth)] {
            if s.is_empty() {
                return Err(format!("{what} has no skinned shape that is drawn"));
            }
        }
        let (mut met, mut first) = (HashMap::new(), vec![]);
        let mut same = |at: (usize, usize), p: &Point| {
            *met.entry(p.pos.map(|v| (v + 0.0).to_bits())).or_insert_with(|| {
                first.push(at);
                first.len() - 1
            })
        };
        let sheets = body.iter().enumerate();
        let one: Vec<Vec<usize>> =
            sheets.map(|(s, b)| b.points.iter().enumerate().map(|(i, p)| same((s, i), p)).collect()).collect();
        let all = body.iter().zip(&one).flat_map(|(b, one)| b.triangles.iter().map(|t| t.map(|p| one[p as usize])));
        // Boots can bring a piece of bare leg that is the body's own: it counts once.
        let mut known = HashSet::new();
        let mut fresh = |t: &[usize; 3]| {
            // From its lowest point on: the back of a face with two sides stays another one.
            let low = (0..3).min_by_key(|i| t[*i]).unwrap_or(0);
            known.insert([0, 1, 2].map(|i| t[(low + i) % 3]))
        };
        let triangles: Vec<[usize; 3]> = all.filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0] && fresh(t)).collect();
        let mut around = vec![vec![]; first.len()];
        triangles.iter().enumerate().for_each(|(n, t)| t.iter().for_each(|p| around[*p].push(n)));
        let mut skin = Skin {
            body,
            cloth,
            one,
            first,
            triangles,
            around,
            out: vec![],
        };
        skin.out = skin.outside(rest);
        Ok(skin)
    }

    /// The body's points, its triangles, and across each a way out of it, twice the area long.
    fn body(&self, places: &[Place]) -> (Vec<V3>, Soup, Vec<V3>) {
        let bent: Vec<Vec<V3>> = self.body.iter().map(|b| b.bent(places)).collect();
        let at: Vec<V3> = self.first.iter().map(|(s, p)| bent[*s][*p]).collect();
        let faces: Vec<[V3; 3]> = self.triangles.iter().map(|t| t.map(|p| at[p])).collect();
        let ways = faces.iter().map(across).collect();
        (at, Soup::new(faces), ways)
    }

    /// All cloth, and by triangle the sheet it is of.
    fn cloth(&self, places: &[Place]) -> (Vec<[V3; 3]>, Vec<usize>) {
        let (mut all, mut of) = (vec![], vec![]);
        for (n, c) in self.cloth.iter().enumerate() {
            let p = c.bent(places);
            all.extend(c.triangles.iter().map(|t| t.map(|i| p[i as usize])));
            of.resize(all.len(), n);
        }
        (all, of)
    }

    fn outside(&self, rest: &[Place]) -> Vec<f32> {
        let (points, body, ways) = self.body(rest);
        let (cloth, _) = self.cloth(rest);
        let middle = |t: &[V3; 3]| times(add(add(t[0], t[1]), t[2]), 1.0 / 3.0);
        let one = |t: &[V3; 3]| -> f32 {
            let n = across(t);
            let n = times(n, 1.0 / length(n));
            if !n.iter().all(|v| v.is_finite()) {
                return 0.0;
            }
            let hit = |s: f32| body.hit(middle(t), times(n, s), FAR, |_, _| true).map(|(d, t)| (d, dot(ways[t], n).signum()));
            // The body's own way out where it is nearest: right also for cloth that lies a little inside the skin.
            let near = [hit(1.0), hit(-1.0)].into_iter().flatten().min_by(|a, b| a.0.total_cmp(&b.0));
            near.map_or_else(
                || {
                    // It hangs clear of the body, which is where its nearest point is.
                    let from = |p: &V3| less(middle(t), *p);
                    let near = points.iter().min_by(|a, b| length(from(a)).total_cmp(&length(from(b))));
                    near.map_or(1.0, |p| dot(n, from(p)).signum())
                },
                |h| h.1,
            )
        };
        cloth.iter().map(one).collect()
    }

    /// `places`: every node's, in the world. The largest spot first.
    pub fn through(&self, tree: &Tree, places: &[Place], actor: &Frame) -> Vec<Spot> {
        let (at, body, ways) = self.body(places);
        let (cloth, of) = self.cloth(places);
        let flat: Vec<V3> = cloth.iter().zip(&self.out).map(|(t, out)| times(across(t), *out)).collect();
        let cloth = Soup::new(cloth);
        let look = |p: usize| -> Option<(f32, V3, usize)> {
            let n = self.around[p].iter().map(|t| ways[*t]).fold([0.0; 3], add);
            let n = Some(times(n, 1.0 / length(n))).filter(|n| n.iter().all(|v| v.is_finite()))?;
            let back = times(n, -1.0);
            let (deep, t) = cloth.hit(at[p], back, DEEP, |_, t| dot(flat[t], n) > GRAZES * length(flat[t]))?;
            // The cloth must lie in the body: the way leaves it only after that. At a bent knee it goes from the thigh into
            // the calf first.
            let own = |t: usize| !self.triangles[t].contains(&p);
            let mut in_parts = 1.0;
            let left = crossings(&body, &ways, at[p], back, own).into_iter().find(|(_, out)| {
                in_parts -= out;
                in_parts == 0.0
            });
            if left.map_or(OPEN, |(d, _)| d) <= deep {
                return None;
            }
            let before = crossings(&body, &ways, at[p], n, own);
            let skin = before.first().map_or(FAR, |s| s.0);
            // More ways out than in: the point is inside another part of the body.
            let inside = before.iter().map(|s| s.1).sum::<f32>() > 0.0;
            let over = cloth.hit(at[p], n, COVER, |_, _| true).map_or(FAR, |c| c.0);
            let hidden = inside || skin < FOLD || over < skin;
            (!hidden).then_some((deep, n, of[t]))
        };
        let mut out: Vec<Option<(f32, V3, usize)>> = (0..at.len()).map(look).collect();
        let mut spots = vec![];
        for start in 0..at.len() {
            let Some(mut deepest) = out[start].take().map(|o| (o, start)) else {
                continue;
            };
            let (mut area, mut todo) = (0.0, vec![start]);
            while let Some(p) = todo.pop() {
                area += self.around[p].iter().map(|t| length(ways[*t]) / 6.0).sum::<f32>();
                for q in self.around[p].iter().flat_map(|t| self.triangles[*t]) {
                    if let Some(o) = out[q].take() {
                        todo.push(q);
                        if o.0 > deepest.0 .0 {
                            deepest = (o, q);
                        }
                    }
                }
            }
            let ((deep, way, cloth), p) = deepest;
            let (s, i) = self.first[p];
            let (sheet, point) = (&self.body[s], &self.body[s].points[i]);
            let most = (0..4).max_by(|a, b| point.weights[*a].total_cmp(&point.weights[*b])).unwrap_or(0);
            let me = actor.inverse();
            spots.push(Spot {
                area,
                deepest: deep,
                at: me
                    .then(&Frame {
                        pos: at[p],
                        ..Frame::default()
                    })
                    .pos,
                bone: tree.nodes[sheet.nodes[point.bones[most] as usize]].name.clone(),
                facing: facing(turned(me.rot, way)),
                cloth: self.cloth[cloth].name.clone(),
            });
        }
        spots.sort_by(|a, b| b.area.total_cmp(&a.area));
        spots
    }

    /// How many points the body has, seams counted once.
    pub fn points(&self) -> usize {
        self.one.iter().flatten().max().map_or(0, |m| m + 1)
    }
}

fn facing(way: V3) -> &'static str {
    let k = (0..3).max_by(|a, b| way[*a].abs().total_cmp(&way[*b].abs())).unwrap_or(0);
    [["left", "right"], ["back", "front"], ["down", "up"]][k][usize::from(way[k] > 0.0)]
}
