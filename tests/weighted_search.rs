use farm_nav::{NavDomain, PathRequest, astar, dijkstra_to_any, reachable_nodes};
use std::collections::BTreeSet;

struct Graph {
    edges: Vec<Vec<(usize, f32)>>,
    estimates: Vec<f32>,
}

impl Graph {
    fn new(size: usize) -> Self {
        Self {
            edges: vec![Vec::new(); size],
            estimates: vec![0.0; size],
        }
    }
}

impl NavDomain for Graph {
    type Node = usize;
    type Profile = ();

    fn neighbors(&self, node: usize, _: (), out: &mut Vec<(usize, f32)>) {
        out.extend_from_slice(&self.edges[node]);
    }

    fn heuristic(&self, from: usize, _: usize, _: ()) -> f32 {
        self.estimates[from]
    }

    fn version(&self) -> u64 {
        1
    }
}

fn request(start: usize, goal: usize) -> PathRequest<usize, ()> {
    PathRequest {
        start,
        goal,
        profile: (),
        allow_partial: false,
    }
}

#[test]
fn a_representably_cheaper_detour_wins_at_every_scale() {
    for unit in [1.0, 1.0 / 1_048_576.0, f32::from_bits(1)] {
        let mut graph = Graph::new(3);
        graph.edges[0] = vec![(2, 3.0 * unit), (1, unit)];
        graph.edges[1] = vec![(2, unit)];
        for path in [
            astar(&graph, request(0, 2)),
            dijkstra_to_any(&graph, 0, &BTreeSet::from([2]), ()),
        ] {
            assert_eq!(path.nodes, [0, 1, 2]);
            assert_eq!(path.total_cost, 2.0 * unit);
        }
        assert_eq!(reachable_nodes(&graph, 0, None, ())[&2], 2.0 * unit);
    }
}

#[test]
fn reachability_respects_an_inclusive_budget_to_the_last_bit() {
    let mut graph = Graph::new(4);
    graph.edges[0] = vec![
        (1, 1.0),
        (2, f32::from_bits(1.0_f32.to_bits() + 1)),
        (3, 0.0),
    ];
    graph.edges[3] = vec![(0, 0.0)];
    let reachable = reachable_nodes(&graph, 0, Some(1.0), ());
    assert_eq!(reachable.keys().copied().collect::<Vec<_>>(), [0, 1, 3]);
}

#[test]
fn partial_path_ties_follow_queue_order_in_both_neighbor_orders() {
    let mut graph = Graph::new(4);
    graph.edges[0] = vec![(1, 1.0), (2, 1.0)];
    graph.estimates = vec![2.0, 1.0, 1.0, 0.0];
    for _ in 0..2 {
        let path = astar(
            &graph,
            PathRequest {
                allow_partial: true,
                ..request(0, 3)
            },
        );
        assert!(!path.found);
        assert_eq!(path.nodes, [0, 2]);
        graph.edges[0].reverse();
    }
}

#[test]
fn rounded_priorities_do_not_expand_superseded_routes() {
    let mut graph = Graph::new(4);
    graph.edges[0] = vec![(1, 3.0), (2, 1.0)];
    graph.edges[2] = vec![(1, 1.0)];
    graph.estimates[1] = 100_000_000.0;
    let path = astar(&graph, request(0, 3));
    assert!(!path.found);
    assert_eq!(path.visited_nodes, 3);
}

#[test]
fn invalid_edges_and_overflow_do_not_create_routes() {
    let mut graph = Graph::new(4);
    graph.edges[0] = vec![(1, -1.0), (1, f32::NAN), (2, f32::MAX), (3, f32::INFINITY)];
    graph.edges[2] = vec![(3, f32::MAX)];
    assert!(!astar(&graph, request(0, 3)).found);
    assert!(!dijkstra_to_any(&graph, 0, &BTreeSet::from([1, 3]), ()).found);
    assert_eq!(reachable_nodes(&graph, 0, None, ()).len(), 2);
    for invalid in [f32::NAN, -1.0] {
        assert!(reachable_nodes(&graph, 0, Some(invalid), ()).is_empty());
    }
}

#[test]
fn a_better_route_can_reopen_an_already_expanded_node() {
    let mut graph = Graph::new(4);
    graph.edges[0] = vec![(1, 3.0), (2, 1.0)];
    graph.edges[2] = vec![(1, 1.0)];
    graph.edges[1] = vec![(3, 5.0)];
    // Admissible but inconsistent. Node 1 is expanded before node 2.
    graph.estimates[2] = 5.0;
    let path = astar(&graph, request(0, 3));
    assert_eq!(path.nodes, [0, 2, 1, 3]);
    assert_eq!(path.total_cost, 7.0);
    assert_eq!(path.visited_nodes, 5);
}

#[test]
fn all_three_node_graphs_match_integer_shortest_paths() {
    const UNIT: f32 = 1.0 / 1_048_576.0;
    const UNREACHABLE: u16 = u16::MAX;
    // Each of six directed edges is absent, free, one tick or three ticks.
    for mut encoding in 0..4_u32.pow(6) {
        let mut graph = Graph::new(3);
        let mut distance = [[UNREACHABLE; 3]; 3];
        for (from, row) in distance.iter_mut().enumerate() {
            for (to, cost) in row.iter_mut().enumerate() {
                if from == to {
                    *cost = 0;
                    continue;
                }
                *cost = [UNREACHABLE, 0, 1, 3][(encoding % 4) as usize];
                encoding /= 4;
                if *cost != UNREACHABLE {
                    graph.edges[from].push((to, f32::from(*cost) * UNIT));
                }
            }
        }
        // Independent Floyd–Warshall oracle in integer ticks.
        for via in 0..3 {
            for from in 0..3 {
                for to in 0..3 {
                    let detour = distance[from][via].saturating_add(distance[via][to]);
                    distance[from][to] = distance[from][to].min(detour);
                }
            }
        }
        for (start, row) in distance.iter().enumerate() {
            let reachable = reachable_nodes(&graph, start, Some(2.0 * UNIT), ());
            for (goal, &ticks) in row.iter().enumerate() {
                let path = astar(&graph, request(start, goal));
                let cost = f32::from(ticks) * UNIT;
                assert_eq!(path.found, ticks != UNREACHABLE);
                if path.found {
                    assert_eq!(path.total_cost, cost);
                    assert_eq!(path.nodes.first(), Some(&start));
                    assert_eq!(path.nodes.last(), Some(&goal));
                }
                assert_eq!(reachable.get(&goal).copied(), (ticks <= 2).then_some(cost));
            }
            let goals = BTreeSet::from([(start + 1) % 3, (start + 2) % 3]);
            let nearest = dijkstra_to_any(&graph, start, &goals, ());
            let best = goals.iter().map(|&goal| row[goal]).min().unwrap();
            assert_eq!(nearest.found, best != UNREACHABLE);
            if nearest.found {
                assert_eq!(nearest.total_cost, f32::from(best) * UNIT);
                assert!(goals.contains(nearest.nodes.last().unwrap()));
            }
        }
    }
}
