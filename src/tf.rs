//! TF tree: stores parent→child transforms and resolves lookups between any
//! two connected frames through their lowest common ancestor.
//!
//! Unlike the Python version, a lookup between disconnected frames returns
//! `None` instead of silently returning a wrong transform.

use std::collections::{HashMap, HashSet};

use crate::msgs::{Quaternion, Transform as TfMsg};

/// Rigid 3D transform: `p' = R p + t`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Iso3 {
    /// Unit quaternion (x, y, z, w).
    pub q: [f64; 4],
    pub t: [f64; 3],
}

impl Iso3 {
    pub const IDENTITY: Iso3 = Iso3 {
        q: [0.0, 0.0, 0.0, 1.0],
        t: [0.0; 3],
    };

    pub fn new(t: [f64; 3], q: [f64; 4]) -> Self {
        let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        let q = if n > 1e-12 && n.is_finite() {
            [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
        } else {
            [0.0, 0.0, 0.0, 1.0]
        };
        Iso3 { q, t }
    }

    #[cfg(test)]
    pub fn planar(x: f64, y: f64, yaw: f64) -> Self {
        let q = Quaternion::from_yaw(yaw);
        Iso3::new([x, y, 0.0], [q.x, q.y, q.z, q.w])
    }

    pub fn from_msg(m: &TfMsg) -> Self {
        let t = m.translation;
        let r = m.rotation;
        Iso3::new([t.x, t.y, t.z], [r.x, r.y, r.z, r.w])
    }

    fn rotate(&self, v: [f64; 3]) -> [f64; 3] {
        // v' = v + 2w(u×v) + 2u×(u×v), with u = q.xyz
        let [x, y, z, w] = self.q;
        let u = [x, y, z];
        let c1 = cross(u, v);
        let c2 = cross(u, c1);
        [
            v[0] + 2.0 * (w * c1[0] + c2[0]),
            v[1] + 2.0 * (w * c1[1] + c2[1]),
            v[2] + 2.0 * (w * c1[2] + c2[2]),
        ]
    }

    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let r = self.rotate(p);
        [r[0] + self.t[0], r[1] + self.t[1], r[2] + self.t[2]]
    }

    /// `self ∘ other`: first apply `other`, then `self`.
    pub fn compose(&self, other: &Iso3) -> Iso3 {
        let [x1, y1, z1, w1] = self.q;
        let [x2, y2, z2, w2] = other.q;
        let q = [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ];
        Iso3::new(self.apply(other.t), q)
    }

    pub fn inverse(&self) -> Iso3 {
        let [x, y, z, w] = self.q;
        let qi = Iso3 {
            q: [-x, -y, -z, w],
            t: [0.0; 3],
        };
        let t = qi.rotate(self.t);
        Iso3 {
            q: qi.q,
            t: [-t[0], -t[1], -t[2]],
        }
    }

    /// Heading of the rotated x axis projected onto the XY plane.
    pub fn yaw(&self) -> f64 {
        let [x, y, z, w] = self.q;
        Quaternion { x, y, z, w }.yaw()
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[derive(Debug, Clone)]
struct Edge {
    parent: String,
    /// Transform from the child frame into the parent frame.
    parent_from_child: Iso3,
}

#[derive(Debug, Default)]
pub struct TfTree {
    edges: HashMap<String, Edge>,
}

fn clean(frame: &str) -> &str {
    frame.trim_start_matches('/')
}

impl TfTree {
    pub fn update(&mut self, parent: &str, child: &str, parent_from_child: Iso3) {
        let (parent, child) = (clean(parent), clean(child));
        if parent.is_empty() || child.is_empty() || parent == child {
            return;
        }
        self.edges.insert(
            child.to_owned(),
            Edge {
                parent: parent.to_owned(),
                parent_from_child,
            },
        );
    }

    pub fn frames(&self) -> Vec<String> {
        let mut set: HashSet<&str> = HashSet::new();
        for (child, e) in &self.edges {
            set.insert(child);
            set.insert(&e.parent);
        }
        let mut v: Vec<String> = set.into_iter().map(str::to_owned).collect();
        v.sort();
        v
    }

    /// Chain from `frame` up to its root: (frame name, root_from_frame).
    fn chain_to_root(&self, frame: &str) -> Vec<(String, Iso3)> {
        let mut out = vec![(frame.to_owned(), Iso3::IDENTITY)];
        let mut acc = Iso3::IDENTITY;
        let mut cur = frame.to_owned();
        let mut seen = HashSet::new();
        seen.insert(cur.clone());
        while let Some(e) = self.edges.get(&cur) {
            // parent_from_frame = parent_from_cur ∘ cur_from_frame
            acc = e.parent_from_child.compose(&acc);
            cur = e.parent.clone();
            if !seen.insert(cur.clone()) {
                break; // cycle guard
            }
            out.push((cur.clone(), acc));
        }
        out
    }

    /// Transform that maps points expressed in `source` into `target`
    /// (`p_target = T * p_source`). `None` if the frames are not connected.
    pub fn lookup(&self, target: &str, source: &str) -> Option<Iso3> {
        let (target, source) = (clean(target), clean(source));
        if target == source {
            return Some(Iso3::IDENTITY);
        }
        let src_chain = self.chain_to_root(source);
        let tgt_chain = self.chain_to_root(target);
        // Lowest common ancestor: first frame of the source chain that also
        // appears in the target chain.
        for (anc, anc_from_src) in &src_chain {
            if let Some((_, anc_from_tgt)) = tgt_chain.iter().find(|(f, _)| f == anc) {
                return Some(anc_from_tgt.inverse().compose(anc_from_src));
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    fn sample_tree() -> TfTree {
        let mut tf = TfTree::default();
        // map -> odom: shifted by (1, 0)
        tf.update("map", "odom", Iso3::planar(1.0, 0.0, 0.0));
        // odom -> base_link: at (2, 0), facing +y
        tf.update("odom", "base_link", Iso3::planar(2.0, 0.0, FRAC_PI_2));
        // base_link -> base_scan: 0.1 forward
        tf.update("base_link", "base_scan", Iso3::planar(0.1, 0.0, 0.0));
        tf
    }

    #[test]
    fn lookup_up_the_tree() {
        let tf = sample_tree();
        let t = tf.lookup("map", "base_scan").unwrap();
        // laser origin: base_link (3, 0) + 0.1 along +y
        assert!(close(t.apply([0.0, 0.0, 0.0]), [3.0, 0.1, 0.0]));
        assert!((t.yaw() - FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn lookup_down_the_tree() {
        let tf = sample_tree();
        // The map origin seen from base_link (the Python version got this wrong).
        let t = tf.lookup("base_link", "map").unwrap();
        let p = t.apply([0.0, 0.0, 0.0]);
        // map origin is 3 m behind-ish: base at (3,0) facing +y → origin is at local (0, 3)
        assert!(close(p, [0.0, 3.0, 0.0]), "{p:?}");
    }

    #[test]
    fn lookup_across_siblings() {
        let mut tf = sample_tree();
        tf.update("base_link", "camera", Iso3::planar(0.0, 0.2, 0.0));
        let t = tf.lookup("base_scan", "camera").unwrap();
        assert!(close(t.apply([0.0, 0.0, 0.0]), [-0.1, 0.2, 0.0]));
    }

    #[test]
    fn disconnected_frames_return_none() {
        let mut tf = sample_tree();
        tf.update("world", "other", Iso3::IDENTITY);
        assert!(tf.lookup("map", "other").is_none());
        assert!(tf.lookup("map", "unknown").is_none());
    }

    #[test]
    fn inverse_roundtrip() {
        let a = Iso3::new([1.0, -2.0, 0.5], [0.1, 0.2, 0.3, 0.9]);
        let id = a.compose(&a.inverse());
        assert!(close(id.apply([0.3, 0.4, 0.5]), [0.3, 0.4, 0.5]));
    }

    #[test]
    fn leading_slash_is_ignored() {
        let tf = sample_tree();
        assert!(tf.lookup("/map", "/base_link").is_some());
    }
}
