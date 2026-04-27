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
from src.visualization.renderer import showGrid


def parseArgs():
    parser = argparse.ArgumentParser(description="Run Project D.A.R.T. C-range generation.")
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

    # C-range uses fixed corner positions so every generated map has the same task.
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

    printRunSummary(result)

    # Headless mode is useful for quick tests; the normal run opens the final map.
    if not commandArguments.noWindow:
        showGrid(
            result.grid,
            fitness=result.fitness,
            generationFound=result.generationFound,
        )


def printRunSummary(result):
    if result.generationFound is None:
        print("No fully valid C-range grid found within the generation limit.")
    else:
        print(f"Valid C-range grid found at generation {result.generationFound}.")

    print(f"Best score: {result.fitness.score:.2f}")
    print(f"Connectivity: {result.fitness.connectivity:.2%}")
    print(f"Path exists: {result.fitness.pathExists}")
    print(f"Reachable/passable cells: {result.fitness.reachableCells}/{result.fitness.passableCells}")
    print(f"Generations evaluated: {len(result.history)}")


if __name__ == "__main__":
    main()
