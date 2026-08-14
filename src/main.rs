//! A minimal A* pathfinder over a square grid of map tiles.
//!
//! The map is one big square made of small squares (tiles). Each tile is either
//! walkable or a wall. Movement is 4-directional and every step costs 1, so the
//! Manhattan distance is an admissible heuristic (it never overestimates the
//! real remaining cost, which is what keeps A* optimal).

use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// A tile coordinate: column `x`, row `y`, with (0, 0) at the top-left.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Pos {
    x: usize,
    y: usize,
}

/// The map: `width * height` tiles stored row by row.
struct Grid {
    width: usize,
    height: usize,
    /// `true` means the tile can be walked on.
    walkable: Vec<bool>,
}

impl Grid {
    /// Builds a grid from ASCII art. `#` is a wall, anything else is floor.
    fn from_ascii(rows: &[&str]) -> Grid {
        let height = rows.len();
        let width = rows[0].chars().count();
        let mut walkable = Vec::with_capacity(width * height);

        for row in rows {
            assert_eq!(row.chars().count(), width, "all rows must be the same width");
            for tile in row.chars() {
                walkable.push(tile != '#');
            }
        }

        Grid { width, height, walkable }
    }

    fn index(&self, p: Pos) -> usize {
        p.y * self.width + p.x
    }

    fn is_walkable(&self, p: Pos) -> bool {
        self.walkable[self.index(p)]
    }

    /// The up to four walkable tiles orthogonally adjacent to `p`.
    fn neighbors(&self, p: Pos) -> Vec<Pos> {
        let mut out = Vec::with_capacity(4);
        let steps: [(isize, isize); 4] = [(0, -1), (1, 0), (0, 1), (-1, 0)];

        for (dx, dy) in steps {
            let nx = p.x as isize + dx;
            let ny = p.y as isize + dy;

            // Stay inside the big square.
            if nx < 0 || ny < 0 || nx >= self.width as isize || ny >= self.height as isize {
                continue;
            }

            let n = Pos { x: nx as usize, y: ny as usize };
            if self.is_walkable(n) {
                out.push(n);
            }
        }

        out
    }
}

/// An entry in the open set, ordered so the `BinaryHeap` pops the smallest `f`.
#[derive(PartialEq, Eq)]
struct Candidate {
    /// f = g + h: estimated total cost of a path through this tile.
    f: u32,
    index: usize,
}

impl Ord for Candidate {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reversed: BinaryHeap is a max-heap, we want the cheapest tile first.
        other.f.cmp(&self.f)
    }
}

impl PartialOrd for Candidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Manhattan distance — the exact cost if the map had no walls at all.
fn heuristic(a: Pos, b: Pos) -> u32 {
    let dx = a.x.abs_diff(b.x);
    let dy = a.y.abs_diff(b.y);
    (dx + dy) as u32
}

/// Finds a cheapest path from `start` to `goal`, or `None` if the goal is walled off.
///
/// The returned path includes both endpoints.
fn a_star(grid: &Grid, start: Pos, goal: Pos) -> Option<Vec<Pos>> {
    let tile_count = grid.width * grid.height;

    // g[i]: cheapest known cost to reach tile i from the start. u32::MAX = unvisited.
    let mut g = vec![u32::MAX; tile_count];
    // came_from[i]: the tile we stepped from to reach tile i, for rebuilding the path.
    let mut came_from = vec![usize::MAX; tile_count];
    // Tiles whose cheapest path is already settled, so we can skip stale heap entries.
    let mut closed = vec![false; tile_count];

    let start_index = grid.index(start);
    let goal_index = grid.index(goal);

    g[start_index] = 0;

    let mut open = BinaryHeap::new();
    open.push(Candidate { f: heuristic(start, goal), index: start_index });

    while let Some(Candidate { index, .. }) = open.pop() {
        // A tile can be pushed more than once; only the first (cheapest) pop counts.
        if closed[index] {
            continue;
        }
        closed[index] = true;

        if index == goal_index {
            return Some(rebuild_path(grid, &came_from, goal_index));
        }

        let current = Pos { x: index % grid.width, y: index / grid.width };

        for neighbor in grid.neighbors(current) {
            let n_index = grid.index(neighbor);
            if closed[n_index] {
                continue;
            }

            // Every step onto an adjacent tile costs 1.
            let tentative_g = g[index] + 1;
            if tentative_g < g[n_index] {
                g[n_index] = tentative_g;
                came_from[n_index] = index;
                open.push(Candidate {
                    f: tentative_g + heuristic(neighbor, goal),
                    index: n_index,
                });
            }
        }
    }

    None
}

/// Walks the `came_from` chain backwards from the goal and flips it around.
fn rebuild_path(grid: &Grid, came_from: &[usize], goal_index: usize) -> Vec<Pos> {
    let mut path = Vec::new();
    let mut index = goal_index;

    loop {
        path.push(Pos { x: index % grid.width, y: index / grid.width });
        if came_from[index] == usize::MAX {
            break;
        }
        index = came_from[index];
    }

    path.reverse();
    path
}

/// Draws the map with the path marked by `*`, the start by `S` and the goal by `G`.
fn render(grid: &Grid, path: &[Pos], start: Pos, goal: Pos) -> String {
    let mut tiles: Vec<char> =
        grid.walkable.iter().map(|&w| if w { '.' } else { '#' }).collect();

    for &p in path {
        tiles[grid.index(p)] = '*';
    }
    tiles[grid.index(start)] = 'S';
    tiles[grid.index(goal)] = 'G';

    tiles
        .chunks(grid.width)
        .map(|row| row.iter().collect::<String>())
        .collect::<Vec<_>>()
        .join("\n")
}

fn main() {
    // The big square: 12x12 small squares, with a few walls in the way.
    let grid = Grid::from_ascii(&[
        "............",
        ".####.......",
        ".#..#.####..",
        ".#..#.#..#..",
        ".#..#.#..#..",
        ".#....#..#..",
        ".#.####..#..",
        ".#.......#..",
        ".#########..",
        "............",
        "..######....",
        "............",
    ]);

    let start = Pos { x: 3, y: 3 };
    let goal = Pos { x: 11, y: 11 };

    match a_star(&grid, start, goal) {
        Some(path) => {
            println!("{}", render(&grid, &path, start, goal));
            println!("\npath length: {} tiles ({} steps)", path.len(), path.len() - 1);
        }
        None => println!("no path from {start:?} to {goal:?}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_shortest_path_on_an_open_grid() {
        let grid = Grid::from_ascii(&["....", "....", "...."]);
        let path = a_star(&grid, Pos { x: 0, y: 0 }, Pos { x: 3, y: 2 }).unwrap();

        // 3 steps right + 2 steps down, so 6 tiles including both endpoints.
        assert_eq!(path.len(), 6);
        assert_eq!(path[0], Pos { x: 0, y: 0 });
        assert_eq!(*path.last().unwrap(), Pos { x: 3, y: 2 });
    }

    #[test]
    fn walks_around_a_wall() {
        let grid = Grid::from_ascii(&["..#..", "..#..", "....."]);
        let path = a_star(&grid, Pos { x: 0, y: 0 }, Pos { x: 4, y: 0 }).unwrap();
        assert_eq!(path.len(), 9);
        assert!(path.iter().all(|&p| grid.is_walkable(p)));
    }

    #[test]
    fn reports_no_path_when_walled_off() {
        let grid = Grid::from_ascii(&["..#..", "..#..", "..#.."]);
        assert!(a_star(&grid, Pos { x: 0, y: 0 }, Pos { x: 4, y: 2 }).is_none());
    }
}
