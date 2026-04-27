# Naming Conventions
## Variables and Functions
Use lowerCamelCase for all variables, function names, and method names.

Correct: `createRandomGrid()`, `currentPosition`, `neighborsList`.

Incorrect: `create_random_grid()`, `current_pos`, `calculateFitness()`.

## Classes
Use PascalCase (UpperCamelCase) for all class definitions.

Correct: `GeneticAlgorithm`, `DStarLite`, `AgentRenderer`.

Incorrect: `genetic_algorithm`, `dStarLite`.

## Constants
Use UPPER_SNAKE_CASE for all global constants and configuration values.

Correct: `GRID_SIZE`, `START_POS`, `COLOR_PASSABLE`.

Incorrect: `gridSize`, `start_pos`.

## Files and Folders
Use snake_case for all directory and file names to maintain compatibility across operating systems.

Correct: `genetic_algo.py`, `d_star_lite.py`, `environment/`.

Incorrect: `GeneticAlgo.py`, `dStarLite.py`.

## Descriptive Naming Policy
Avoid cryptic abbreviations or single-letter variables. Names must be intentful and descriptive.

Prohibited: `c`, `r`, `o`, `p`, `dr`, `dc`.

Required: `columnCoordinate`, `rowCoordinate`, `obstacleDensity`, `currentPosition`, `rowOffset`.