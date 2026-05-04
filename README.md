# Project D.A.R.T.
**D**ynamic **A**gent **R**eplanning and **T**raversal

Project D.A.R.T. is an adaptive procedural environment generator and dynamic pathfinding system developed for B351/Q351. The current codebase generates navigable 2D grid environments with a genetic algorithm, scores those maps with connectivity and A* pathfinding signals, then runs a single agent through the selected map with D* Lite dynamic replanning.

## How the Parts Work Together

1. `main.py` is the entry point. It reads command-line options, creates a map generator, runs navigation, prints metrics, and optionally opens the Pygame visualization.
2. `src/environment/genetic_algorithm.py` evolves candidate grid maps through selection, crossover, mutation, and elitism.
3. `src/environment/fitness.py` scores each map using connectivity, path existence, A* path length, obstacle density, and chokepoint count.
4. `src/navigation/a_star.py` provides the baseline shortest-path search used by the fitness function and by the D* Lite comparison metric.
5. `src/navigation/d_star_lite.py` simulates a single agent moving through a partially known map. Obstacles are revealed near the agent, and D* Lite replans incrementally.
6. `src/visualization/renderer.py` draws the final grid, traversal path, discovered obstacles, and replan positions in a Pygame window.

## Core Features and Algorithms

### Procedural Generation via Genetic Algorithm

The genetic algorithm evolves a population of grid environments. In this project, "GA" is short for genetic algorithm: it repeatedly selects, combines, and mutates candidate maps until it finds a strong one.

* **Chromosome Representation:** Each chromosome is a flattened binary array representing an N x N grid where `0` is passable and `1` is an obstacle. Start and goal cells are always passable.
* **Evolutionary Mechanics:** A population of P grids is initialized with random obstacle placement at a fixed density. Each generation applies tournament selection, single-point crossover, bit-flip mutation, and elitism.
* **Fitness Function:** The fitness function uses a weighted sum. It checks connectivity through flood fill and uses A* pathfinding as a navigation-performance signal. The score includes connectivity, path existence, path length, obstacle density, and chokepoint count.

### Pathfinding and Agent Navigation

The implemented navigation pipeline uses A* as a baseline and D* Lite for dynamic replanning.

* **Baseline Search (A*):** A* uses the Manhattan distance heuristic and Python's built-in `heapq` priority queue. Its path cost feeds into map fitness, and its node-expansion count is used as a comparison against D* Lite replanning.
* **Dynamic Replanning (D* Lite):** D* Lite starts with a mostly unknown map. As the agent moves, nearby obstacles are revealed. The planner updates only affected graph regions instead of restarting the whole search from scratch.
* **Single-Agent Scope:** The current runnable demo is single-agent A-range navigation.

### Future Goal: Cooperative Multi-Agent Pathfinding

Cooperative multi-agent pathfinding is a future goal, not part of the current `src/` implementation. The intended approach is for multiple agents to share a time-extended state space `(x, y, t)`, reserve planned cells over time, and avoid collisions without a centralized controller.

## Technology Stack

All main project logic is implemented from scratch without pathfinding or procedural-generation libraries.

* **Python:** Main implementation language. The Conda environment pins Python 3.13; the code uses modern type hints and should be run with Python 3.10 or newer.
* **NumPy:** Grid representation, chromosome conversion, random map generation, and array operations.
* **Pygame:** Interactive visualization for generated maps and single-agent traversal.
* **Matplotlib:** Listed for paper/result plotting work. The core demo does not require writing Matplotlib code.
* **Tectonic:** Included in `environment.yml` for building the LaTeX paper when using the Conda/Mamba setup.

## Project Folder Structure

```text
project-dart/
|-- main.py                         # CLI entry point for generation, navigation, metrics, and visualization.
|-- environment.yml                 # Miniforge/Mamba environment with Python, NumPy, Pygame, Matplotlib, and Tectonic.
|-- requirements.txt                # pip fallback for the Python runtime dependencies.
|-- README.md                       # Project overview, structure, and run instructions.
|-- STYLE_GUIDE.md                  # Naming/style guidance for source code.
|
|-- src/
|   |-- config.py                   # Shared constants for grid size, GA settings, scoring weights, and colors.
|   |
|   |-- environment/
|   |   |-- grid.py                 # Grid creation, chromosome conversion, and neighbor lookup helpers.
|   |   |-- connectivity.py         # Flood fill, connectivity checks, and unreachable-cell cleanup.
|   |   |-- fitness.py              # Weighted fitness scoring for generated maps.
|   |   |-- genetic_algorithm.py    # Population initialization, selection, crossover, mutation, and run loop.
|   |
|   |-- navigation/
|   |   |-- a_star.py               # Baseline A* pathfinding and node-expansion tracking.
|   |   |-- d_star_lite.py          # Single-agent D* Lite replanning simulation.
|   |
|   |-- visualization/
|       |-- renderer.py             # Pygame renderer for maps, paths, agents, obstacles, and replans.
|
|-- experiments/
|   |-- results/                    # Place for generated experiment outputs.
|
|-- paper/
|   |-- figures/                    # Screenshots and generated figures used by the paper/poster.
|   |-- research-paper/             # LaTeX draft, rendered PDF, and paper reference materials.
|   |-- poster/                     # Poster PDF and related presentation assets.
```

Local folders such as `.venv/`, `__pycache__/`, and `.DS_Store` files are generated by the machine and are not part of the project source.

## Install and Run

### Option A: Miniforge/Mamba Setup

Use this path if you have Miniforge or Mambaforge installed.

```bash
mamba env create -f environment.yml
mamba activate project-dart
```

If the environment already exists, update it instead:

```bash
mamba env update -f environment.yml
mamba activate project-dart
```

### Option B: Python venv Setup

Use this path if you want a standard Python virtual environment instead of Conda/Mamba.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

### Quick Smoke Test

This is the fastest way for a new person to confirm that dependencies import correctly and the code can run without opening a window.

```bash
python main.py --no-window --population 5 --generations 1 --seed 1
```

The command should print a run summary with map fitness, A* path length, D* Lite traversal status, replan count, D* Lite node expansions, and full A* restart node expansions.

### Full Headless Run

This runs the default 20 x 20 configuration without opening Pygame.

```bash
python main.py --no-window
```

### Visual Demo

This runs the default demo and opens the Pygame visualization.

```bash
python main.py
```

The normal run opens a Pygame window and animates the D* Lite traversal. Obstacles are hidden at first, revealed as the agent moves, and replan locations are highlighted during the run. Press `q`, `Escape`, or close the window to exit.

### Useful CLI Options

```bash
python main.py --help
```

Common options:

* `--grid-size`: Width and height of the square grid.
* `--population`: Number of candidate maps per generation.
* `--generations`: Number of generations to evaluate.
* `--obstacle-density`: Target probability that a cell starts as an obstacle.
* `--mutation-rate`: Per-cell mutation probability during GA evolution.
* `--seed`: Random seed for repeatable runs.
* `--no-window`: Print results without opening Pygame.

### Optional Paper Build

If you installed the Mamba environment, Tectonic can compile the LaTeX paper.

```bash
tectonic paper/research-paper/project-dart-roughDraft.tex
```

## Project Milestones

* **Phase 1 (C-range):** Implement a genetic algorithm that produces connected, solvable N x N grid environments.
* **Phase 2 (B-range):** Add A* pathfinding and feed path quality back into the generator fitness score.
* **Phase 3 (A-range):** Add D* Lite dynamic replanning with hidden obstacles, obstacle discovery, and real-time visualization.
* **Future Goal:** Add cooperative multi-agent pathfinding with collision avoidance through time-extended reservations.

## Grading-Focused Notes

* Source files include short top-of-file comments/docstrings explaining what each file contributes.
* The README explains how generation, scoring, pathfinding, replanning, and visualization fit together.
* New users can install dependencies with either `environment.yml` or `requirements.txt`.
* There is no separate automated test suite yet. Use the `--no-window` smoke test to verify the runnable code path.

## Team Members

* Ryder Caswell (rcaswel)
* Luke Horman (ljhorman)
* Alonso Carrasco (alscarr)
