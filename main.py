"""CLI entry point for Project D.A.R.T.

Runs map generation, dynamic navigation, metric printing, and optional Pygame display.
"""

import argparse

from src.config import (
    GENERATIONS,
    GRID_SIZE,
    MUTATION_RATE,
    OBSTACLE_DENSITY,
    POPULATION_SIZE,
    RANDOM_SEED,
)
from src.environment.genetic_algorithm import GeneticMapGenerator
from src.navigation.d_star_lite import simulateDynamicNavigation


def parseArgs():
    parser = argparse.ArgumentParser(description="Run Project D.A.R.T. A-range navigation.")
    parser.add_argument("--grid-size", dest="gridSize", type=int, default=GRID_SIZE)
    parser.add_argument("--population", type=int, default=POPULATION_SIZE)
    parser.add_argument("--generations", type=int, default=GENERATIONS)
    parser.add_argument(
        "--obstacle-density",
        dest="obstacleDensity",
        type=float,
        default=OBSTACLE_DENSITY,
    )
    parser.add_argument(
        "--mutation-rate",
        dest="mutationRate",
        type=float,
        default=MUTATION_RATE,
    )
    parser.add_argument("--seed", type=int, default=RANDOM_SEED)
    parser.add_argument(
        "--no-window",
        dest="noWindow",
        action="store_true",
        help="Run the genetic algorithm and print results without opening the Pygame window.",
    )
    return parser.parse_args()


def main():
    commandArguments = parseArgs()

    # Fixed corner positions give every generated map the same navigation task.
    startPosition = (0, 0)
    goalPosition = (commandArguments.gridSize - 1, commandArguments.gridSize - 1)
    generator = GeneticMapGenerator(
        gridSize=commandArguments.gridSize,
        populationSize=commandArguments.population,
        generations=commandArguments.generations,
        obstacleDensity=commandArguments.obstacleDensity,
        mutationRate=commandArguments.mutationRate,
        startPosition=startPosition,
        goalPosition=goalPosition,
        seed=commandArguments.seed,
    )
    result = generator.run()
    dynamicNavigation = simulateDynamicNavigation(result.grid, startPosition, goalPosition)

    printRunSummary(result, dynamicNavigation)

    # Headless mode is useful for quick tests; the normal run opens the final map.
    if not commandArguments.noWindow:
        from src.visualization.renderer import showGrid

        showGrid(
            result.grid,
            fitness=result.fitness,
            generationFound=result.generationFound,
            dynamicNavigation=dynamicNavigation,
        )


def printRunSummary(result, dynamicNavigation):
    if result.generationFound is None:
        print("No fully valid A-range map found within the generation limit.")
    else:
        print(f"Best valid A-range map found at generation {result.generationFound}.")

    print(f"Best score: {result.fitness.score:.2f}")
    print(f"Connectivity: {result.fitness.connectivity:.2%}")
    print(f"Path exists: {result.fitness.pathExists}")
    print(f"A* path length: {result.fitness.pathLength}")
    print(f"Obstacle density: {result.fitness.obstacleDensity:.2%}")
    print(f"Chokepoints: {result.fitness.chokepointCount}")
    print(f"Reachable/passable cells: {result.fitness.reachableCells}/{result.fitness.passableCells}")
    print(f"Generations evaluated: {len(result.history)}")
    print(f"D* Lite reached goal: {dynamicNavigation.reachedGoal}")
    print(f"D* Lite traversal steps: {dynamicNavigation.stepsTaken}")
    print(f"D* Lite replans: {len(dynamicNavigation.replanStepIndexes)}")
    print(f"D* Lite node expansions: {dynamicNavigation.dStarNodeExpansions}")
    print(f"Full A* restart node expansions: {dynamicNavigation.fullAStarNodeExpansions}")


if __name__ == "__main__":
    main()
