"""Grid and chromosome helpers shared by generation, scoring, and navigation."""

import numpy
from src.config import GRID_SIZE, START_POS, GOAL_POS, OBSTACLE_DENSITY


PASSABLE = 0
OBSTACLE = 1


def pinStartAndGoal(grid, startPosition=START_POS, goalPosition=GOAL_POS):
    # Keep start and goal cells open after random generation or mutation.
    grid[startPosition] = PASSABLE
    grid[goalPosition] = PASSABLE
    return grid


def createRandomGrid(
    gridSize=GRID_SIZE,
    obstacleDensity=OBSTACLE_DENSITY,
    startPosition=START_POS,
    goalPosition=GOAL_POS,
    randomGenerator=None,
):
    randomGenerator = randomGenerator or numpy.random.default_rng()
    totalCellsCount = gridSize * gridSize

    # 0 represents passable space, 1 represents an obstacle
    gridFlatArray = randomGenerator.choice(
        [PASSABLE, OBSTACLE],
        totalCellsCount,
        True,
        [1 - obstacleDensity, obstacleDensity],
    )

    newGridArray = gridFlatArray.reshape((gridSize, gridSize)).astype(numpy.uint8)
    return pinStartAndGoal(newGridArray, startPosition, goalPosition)


def getNeighbors(currentPosition, gridSize=GRID_SIZE):
    rowCoordinate, columnCoordinate = currentPosition
    neighborsList = []

    # Define adjacent movements: Right, Left, Down, Up
    potentialDirections = [(0, 1), (0, -1), (1, 0), (-1, 0)]

    for rowOffset, columnOffset in potentialDirections:
        neighborRow = rowCoordinate + rowOffset
        neighborColumn = columnCoordinate + columnOffset

        # Add neighbor only if it resides within grid bounds
        if 0 <= neighborRow < gridSize and 0 <= neighborColumn < gridSize:
            neighborsList.append((neighborRow, neighborColumn))

    return neighborsList


def gridToChromosome(grid):
    return numpy.asarray(grid, dtype=numpy.uint8).reshape(-1).copy()


def chromosomeToGrid(
    chromosome,
    gridSize=GRID_SIZE,
    startPosition=START_POS,
    goalPosition=GOAL_POS,
):
    grid = numpy.asarray(chromosome, dtype=numpy.uint8).reshape((gridSize, gridSize)).copy()
    return pinStartAndGoal(grid, startPosition, goalPosition)
