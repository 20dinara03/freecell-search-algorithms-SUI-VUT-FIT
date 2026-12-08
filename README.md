# FreeCell Search Algorithms (SUI / FIT VUT)

Private portfolio mirror of a collaborative coursework project for **Artificial Intelligence and Machine Learning (SUI)** at [FIT BUT](https://www.fit.vut.cz/study/course/SUI/.en).

This repository implements classical **AI search** for solving [FreeCell](https://en.wikipedia.org/wiki/FreeCell) deals on top of a C++17 teaching framework: **BFS**, depth-limited **DFS**, and **A\*** with admissible / provided heuristics, plus memory-aware exploration.

> **Visibility:** Private. Course materials, assignment framing, and redistribution rights must be reviewed before any public release.

## Co-authorship

| Author | Role (from Git history) |
| --- | --- |
| **Dinara Garipova** (`20dinara03` / `xgarip00`) | Primary implementation of search strategies in `sui-solution.cc`, BFS iteration & debugging, memory-limit integration |
| **Evgeny Torbin** (`xtorbi00`) | Project bootstrap, state hashing support, collaborative BFS work |

Commit authors are preserved as originally recorded. This portfolio mirror does **not** rewrite Git history or reassign authorship.

## Algorithms & engineering

| Solver | CLI | Technique |
| --- | --- | --- |
| Restarting greedy | `--solver dummy` | Random 1-path restarts (baseline) |
| Breadth-first search | `--solver bfs` | FIFO frontier, hash-set of explored states, path reconstruction via parent pointers |
| Depth-first search | `--solver dfs` | Stack frontier with `--dls-limit`, early abort on RSS memory limit |
| A\* | `--solver a_star` | Priority queue on \(f = g + h\); heuristics `nb_not_home` (framework) and `student` (stub / course hook) |

Engineering highlights in the student solution:

- State identity via serialized `SearchState` hashing (`std::hash` over stream form)
- Explicit **RSS memory guard** (`getCurrentRSS()` vs `--mem-limit`) with safety reserve
- Path reconstruction for BFS through a parent linked structure
- A\* cost map to avoid re-expanding worse paths to the same state

Framework extras (course-provided): deal generation, `--easy-mode N` reverse-move deals, evaluation harness, Catch2 tests.

## Tech stack

- **Language:** C++17  
- **Build:** GNU Make / `g++`  
- **Concurrency / OS:** `std::thread` (POSIX); Windows builds may need `-lpsapi` for memory APIs  
- **License of framework + solution tree:** [GNU GPL v3](./LICENSE)

## Project structure

| Path | Purpose |
| --- | --- |
| `sui-solution.cc` | Student search implementations (BFS / DFS / A\* / heuristic hook) |
| `search-strategies.h` | Strategy interfaces |
| `game.*`, `card*`, `move.*` | FreeCell domain model |
| `fc-sui.cc` | CLI runner & experiment harness |
| `test.cc` | Catch2 unit / integration tests |
| `Makefile` | Build `fc-sui` and `test-bin` |

Branches preserved: `main` (framework stub), `xgarip00` (**default** — complete student solution), `xtorbi00`.

## Build & run

```bash
make            # produces ./fc-sui
make test       # Catch2 suite via ./test-bin
```

Windows (MinGW example without Make):

```bash
g++ -std=c++17 -O2 -c *.cc
# link object files into fc-sui.exe (add -lpsapi if required for memusage)
```

Usage:

```bash
./fc-sui <nb_deals> <seed> --solver bfs --easy-mode 12 --mem-limit 500000000
./fc-sui 5 42 --solver dfs --dls-limit 20 --easy-mode 12 --mem-limit 500000000
./fc-sui 5 42 --solver a_star --heuristic nb_not_home --easy-mode 15 --mem-limit 500000000
```

### Local verification snapshot (Windows, g++ UCRT64, 2026-12-08)

| Solver | Deals | Easy mode | Solved | Avg length | Avg time | States expanded |
| --- | --- | --- | --- | --- | --- | --- |
| dummy | 3 | 10 | 3/3 (100%) | 14.67 | 211 µs | 88 |
| bfs | 5 | 12 | 5/5 (100%) | 2.0 | 7.7 ms | 1772 |
| dfs | 5 | 12 | 5/5 (100%) | 16.4 | 40.0 ms | 20585 |
| a_star (`nb_not_home`) | 5 | 15 | 5/5 (100%) | 2.2 | 2.7 ms | 487 |

Blind search is intended for `--easy-mode` deals; fully random deals can be extremely deep.

## Academic & redistribution notice

- Original teaching framework is provided by the SUI course at FIT VUT; solution code is joint student work.
- This GitHub copy is a **portfolio archive**. Keep **Private** until redistribution of assignment text, binaries, and derivative works is explicitly cleared.
- GPL-3 obligations apply to distribution of the combined work.
- Do not present co-authored commits as sole authorship.

## Upstream course context

Public course page: [SUI – Artificial Intelligence and Machine Learning](https://www.fit.vut.cz/study/course/SUI/.en).
