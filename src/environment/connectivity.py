"""Flood-fill utilities for connectivity validation and unreachable-cell cleanup."""

from collections import deque

import numpy

from src.config import GOAL_POS, START_POS
from src.environment.grid import OBSTACLE, PASSABLE, getNeighbors, pinStartAndGoal


def floodFill(grid, startPosition=START_POS):
    # Return the set of passable cells reachable from start.
    if grid[startPosition] == OBSTACLE:
        return set()

    # Iterative flood fill avoids recursion limits on larger grids.
    gridSize = grid.shape[0]
    visited = {startPosition}
    frontier = deque([startPosition])

    while frontier:
        currentPosition = frontier.popleft()

        for neighborPosition in getNeighbors(currentPosition, gridSize):
            if neighborPosition in visited or grid[neighborPosition] == OBSTACLE:
                continue

            visited.add(neighborPosition)
            frontier.append(neighborPosition)

    return visited


def passableCells(grid):
    rowCoordinates, columnCoordinates = numpy.where(grid == PASSABLE)
    return set(zip(rowCoordinates.tolist(), columnCoordinates.tolist()))


def connectivityRatio(grid, startPosition=START_POS):
    openCells = passableCells(grid)
    if not openCells:
        return 0.0

    reachableCells = floodFill(grid, startPosition)
    return len(reachableCells) / len(openCells)


def isGoalReachable(grid, startPosition=START_POS, goalPosition=GOAL_POS):
    return goalPosition in floodFill(grid, startPosition)


def isFullyConnected(grid, startPosition=START_POS):
    return connectivityRatio(grid, startPosition) == 1.0


def isValidCRangeGrid(grid, startPosition=START_POS, goalPosition=GOAL_POS):
    # all open cells are connected and a start-goal path exists.
    return isFullyConnected(grid, startPosition) and isGoalReachable(
        grid,
        startPosition,
        goalPosition,
    )


def reachableMask(grid, startPosition=START_POS):
    mask = numpy.zeros(grid.shape, dtype=bool)
    for rowCoordinate, columnCoordinate in floodFill(grid, startPosition):
        mask[rowCoordinate, columnCoordinate] = True
    return mask


def removeDisconnectedOpenCells(grid, startPosition=START_POS, goalPosition=GOAL_POS):
    repairedGrid = grid.copy()
    reachableCells = floodFill(repairedGrid, startPosition)
    gridSize = repairedGrid.shape[0]

    # C/B-range maps should not leave unreachable open pockets in the final grid.
    for rowCoordinate in range(gridSize):
        for columnCoordinate in range(gridSize):
            currentPosition = (rowCoordinate, columnCoordinate)
            if currentPosition in (startPosition, goalPosition):
                continue
            if repairedGrid[currentPosition] == PASSABLE and currentPosition not in reachableCells:
                repairedGrid[currentPosition] = OBSTACLE

    return pinStartAndGoal(repairedGrid, startPosition, goalPosition)
