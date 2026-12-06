//! Dijkstra shortest path with one-way edge restrictions.
//!
//! Matches Python `routing/dijkstra.py`. The adjacency is the Python
//! shape — per node a list of `(v, w, eid, forward)` — so oneway handling
//! stays in the graph builder exactly like the original.

use std::collections::BinaryHeap;

/// Return (distance, node sequence, edge id sequence), or `None` when the
/// destination is unreachable.
pub fn dijkstra(
    adj: &[Vec<(usize, f64, usize, bool)>],
    n: usize,
    src: usize,
    dst: usize,
) -> Option<(f64, Vec<usize>, Vec<usize>)> {
    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![usize::MAX; n];
    let mut prev_edge = vec![usize::MAX; n];
    dist[src] = 0.0;

    // BinaryHeap is a max-heap; negate the distance to get the min-heap.
    let mut pq = BinaryHeap::new();
    pq.push(std::cmp::Reverse((OrderedF64(0.0), src)));

    while let Some(std::cmp::Reverse((OrderedF64(d), u))) = pq.pop() {
        if d > dist[u] + 1e-12 {
            continue;
        }
        if u == dst {
            break;
        }
        for &(v, w, eid, _fwd) in &adj[u] {
            let nd = d + w;
            if nd < dist[v] - 1e-12 {
                dist[v] = nd;
                prev[v] = u;
                prev_edge[v] = eid;
                pq.push(std::cmp::Reverse((OrderedF64(nd), v)));
            }
        }
    }

    if !dist[dst].is_finite() {
        return None;
    }
    let mut path = vec![dst];
    let mut used = vec![];
    while path[path.len() - 1] != src {
        let step = path[path.len() - 1];
        let p = prev[step];
        if p == usize::MAX {
            return None;
        }
        used.push(prev_edge[step]);
        path.push(p);
    }
    path.reverse();
    used.reverse();
    Some((dist[dst], path, used))
}

/// f64 wrapper with total ordering for the priority queue.
#[derive(Debug, Clone, Copy, PartialEq)]
struct OrderedF64(f64);

impl Eq for OrderedF64 {}

impl PartialOrd for OrderedF64 {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OrderedF64 {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.partial_cmp(&other.0).unwrap_or(std::cmp::Ordering::Equal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 0 --(1)-- 1 --(2)-- 2, plus a slow parallel 0 --(10)-- 2.
    fn graph() -> Vec<Vec<(usize, f64, usize, bool)>> {
        vec![
            vec![(1, 1.0, 0, true), (2, 10.0, 2, true)],
            vec![(0, 1.0, 0, true), (2, 2.0, 1, true)],
            vec![(1, 2.0, 1, true), (0, 10.0, 2, true)],
        ]
    }

    #[test]
    fn picks_the_short_chain() {
        let (d, path, used) = dijkstra(&graph(), 3, 0, 2).unwrap();
        assert!((d - 3.0).abs() < 1e-9);
        assert_eq!(path, vec![0, 1, 2]);
        assert_eq!(used, vec![0, 1]);
    }

    #[test]
    fn unreachable_is_none() {
        // Node 3 isolated.
        let adj = vec![
            vec![(1, 1.0, 0, true)],
            vec![(0, 1.0, 0, true)],
            vec![],
        ];
        assert!(dijkstra(&adj, 3, 0, 2).is_none());
    }
}
