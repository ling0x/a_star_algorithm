# a_star_algorithm

A minimal A* pathfinder over a square grid of map tiles, in dependency-free Rust.

Movement is 4-directional and every step costs 1, so the Manhattan distance is an
admissible heuristic and the path found is a shortest one.

## Run

```sh
cargo run
cargo test
```

Output — `#` wall, `*` path, `S` start, `G` goal:

```
............
.####*******
.#..#*####.*
.#.S#*#..#.*
.#.*#*#..#.*
.#.***#..#.*
.#.####..#.*
.#.......#.*
.#########.*
...........*
..######...*
...........G

path length: 25 tiles (24 steps)
```

## Try your own map

Edit the ASCII grid and the `start` / `goal` coordinates in `main` (`src/main.rs`).
`#` is a wall, anything else is floor.
