# Project D.A.R.T.
**D**ynamic **A**gent **R**eplanning and **T**raversal

Project D.A.R.T. is an adaptive procedural environment generator and dynamic pathfinding system developed for B351/Q351. We are building a system that generates navigable 2D grid environments using a genetic algorithm. Autonomous agents then navigate these maps. Coupling generation and navigation so the two inform each other presents the main challenge. Prior approaches treat generation and navigation as independent problems. This project treats them as a co-optimization.

## Core Features and Algorithms

### Procedural Generation via Genetic Algorithm
The genetic algorithm evolves a population of grid environments. In this project, "GA" is short for genetic algorithm: it repeatedly selects, combines, and mutates candidate maps until it finds a strong one.
* **Chromosome Representation:** Each chromosome is a flattened binary array representing an N x N grid where 0 is passable and 1 is an obstacle. Start and goal cells are always passable.
* **Evolutionary Mechanics:** A population of P grids is initialized with random obstacle placement at a fixed density. Each generation applies tournament selection and random bit-flip mutation. It also uses single-point crossover on the flat array.
* **Fitness Function:** The fitness function uses a weighted sum. It checks connectivity through a flood fill from the start. The generator is directly shaped by the navigation agent's performance. The fitness function scores all five criteria: connectivity, path existence, path length, obstacle density, and chokepoint count.

### Pathfinding and Agent Navigation
The navigation component scales from A* at baseline up to D* Lite for dynamic replanning.
* **Baseline Search (A*):** Standard A* relies on the Manhattan distance heuristic. It uses Python's built-in heapq for the priority queue. This data feeds into the fitness function.
* **Dynamic Replanning (D* Lite):** This is an incremental replanning algorithm by Koenig and Likhachev (2002). The agent begins with a known map and plans a path to the goal. Previously unknown obstacles are revealed as the agent moves. The agent updates only the affected portion of its plan instead of replanning entirely. Time complexity per replan is proportional to the size of the changed region, not the full graph.
* **Cooperative Multi-Agent Pathfinding (Stretch Goal):** Multiple agents navigate the same generated environment simultaneously without collision. Agents operate without centralized control. Multiple agents share a time-extended state space (x,y,t). Each agent plans its path in sequence. Deconfliction is handled by path reservation.

## Technology Stack
We must implement all main logic from scratch without relying on pathfinding or generation libraries. 
* **NumPy:** Used for grid array representation and operations (e.g., flood fill, indexing, obstacle masking). Speeds up grid manipulation with vectorized operations.
* **Pygame:** Used to visualize the environment generation process and agent navigation in real time. Handles rendering the grid, animating the agent's path, and displaying the fitness score per generation.
* **Matplotlib:** Used to generate graphs for the technical paper. These include fitness convergence curves, path length distributions, and agent count against completion time.

## Project Folder Structure
```text
project-dart/
|-- src/
|   |-- environment/
|   |-- navigation/
|   |-- visualization/
|
|-- experiments/
|   |-- results/
|
|-- paper/
    |-- figures/
```
** NOT Final just a starting point

## Running the C-range Demo

Using Miniforge:

```bash
mamba env create -f environment.yml
mamba activate project-dart
python main.py
```

For a terminal-only run without opening the Pygame window:

```bash
python main.py --no-window
```

## Project Milestones
* **Phase 1 (C-range):** Implement a genetic algorithm that produces connected, solvable N x N grid environments. Pygame window displays the final generated environment.
* **Phase 2 (B-range):** A* finds a valid path from start to goal on any generated map. Fitness function incorporates A* path cost as a difficulty signal, creating a feedback loop between generation and navigation. Pygame window displays the generated environment and animates the agent navigating the solution path.
* **Phase 3 (A-range):** Replace A* with D* Lite. Obstacles are revealed mid-navigation and the agent replans in real time without restarting. Visualization shows the agent encountering and replanning around new obstacles live.

## Team Members
* Ryder Caswell
* Luke Horman
* Alonso Carrasco
