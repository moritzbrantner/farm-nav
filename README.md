# farm-nav

Deterministic, dependency-free pathfinding for grid and graph games.

`farm_nav` searches any caller-supplied graph that implements `NavDomain` (neighbors, heuristic, and a domain version). It provides:

- `astar` with optional partial paths toward the closest reachable node,
- `dijkstra_to_any` for nearest-of-many goals,
- `reachable_nodes` for flood-fill reachability,
- movement profiles so one domain can serve several agent types,
- `PathCache`, a bounded cache keyed by domain version, endpoints and profile.

## Search contract

Supply finite, nonnegative edge costs. All three searches accumulate costs in `f32` and accept every strictly cheaper representable route. Invalid edges and overflowing sums are skipped. A reachability budget includes its exact endpoint. A negative or NaN budget admits no nodes, while `None` is unbounded.

For A*, supply a finite, nonnegative lower bound on remaining cost that is zero at the goal. For example, on a four-neighbor grid multiply Manhattan distance by the minimum step cost. On a graph with no useful lower bound, use zero. A node can be expanded again if a cheaper route is discovered. Superseded queue entries do not count toward `visited_nodes`.

Equal queue priorities favor the greater node under `Ord`. Partial paths rank reachable nodes by lower heuristic, then lower accumulated cost, then the same stable node ordering. If no node improves on the start, the path is empty. A partial result has `found == false` even when it contains steps.

## Usage

Pin a commit in `Cargo.toml`:

```toml
[dependencies]
farm_nav = { git = "https://github.com/moritzbrantner/farm-nav", rev = "<commit>" }
```

See `tests/` for complete grid examples.

## Development

```sh
cargo fmt --all -- --check
cargo clippy --all-targets -- -D warnings
cargo test
```

## Origin

Extracted from the private farm game engine (`crates/farm_nav`) with its history preserved.

## License

MIT
