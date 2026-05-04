"""Map fitness scoring for connectivity, A* path quality, density, and chokepoints."""

from dataclasses import dataclass

from src.config import (
    CHOKEPOINT_WEIGHT,
    CONNECTIVITY_WEIGHT,
    GOAL_POS,
    OBSTACLE_DENSITY,
    OBSTACLE_DENSITY_WEIGHT,
    PATH_EXISTS_WEIGHT,
    PATH_LENGTH_WEIGHT,
    START_POS,
    TARGET_CHOKEPOINT_RATIO,
    TARGET_PATH_RATIO,
    VALID_MAP_BONUS,
)
from src.environment.connectivity import (
    connectivityRatio,
    floodFill,
    isValidCRangeGrid,
)
from src.environment.grid import OBSTACLE, PASSABLE, getNeighbors
from src.navigation.a_star import calculateManhattanDistance, findAStarPath


@dataclass(frozen=True)
class FitnessResult:
    score: float
    connectivity: float
    pathExists: bool
    reachableCells: int
    passableCells: int
    pathLength: int
    pathLengthScore: float
    obstacleDensity: float
    obstacleDensityScore: float
    chokepointCount: int
    chokepointScore: float
    path: list[tuple[int, int]]
    valid: bool


def evaluateMapFitness(grid, startPosition=START_POS, goalPosition=GOAL_POS):
    reachableCells = floodFill(grid, startPosition)
    passableCells = int((grid == PASSABLE).sum())
    connectivity = connectivityRatio(grid, startPosition)
    pathResult = findAStarPath(grid, startPosition, goalPosition)
    pathExists = pathResult.pathExists
    valid = isValidCRangeGrid(grid, startPosition, goalPosition)
    obstacleDensity = calculateObstacleDensity(grid)
    chokepointCount = countChokepoints(grid, startPosition, goalPosition)

    connectivityScore = connectivity * 100.0
    pathExistsScore = 100.0 if pathExists else 0.0
    pathLengthScore = calculatePathLengthScore(pathResult.cost, startPosition, goalPosition)
    obstacleDensityScore = calculateObstacleDensityScore(obstacleDensity)
    chokepointScore = calculateChokepointScore(chokepointCount, passableCells)

    # Invalid maps guide evolution, but valid maps must always outrank disconnected ones.
    score = (
        CONNECTIVITY_WEIGHT * connectivityScore
        + PATH_EXISTS_WEIGHT * pathExistsScore
    )
    if valid:
        score += (
            PATH_LENGTH_WEIGHT * pathLengthScore
            + OBSTACLE_DENSITY_WEIGHT * obstacleDensityScore
            + CHOKEPOINT_WEIGHT * chokepointScore
            + VALID_MAP_BONUS
        )

    return FitnessResult(
        score=score,
        connectivity=connectivity,
        pathExists=pathExists,
        reachableCells=len(reachableCells),
        passableCells=passableCells,
        pathLength=pathResult.cost,
        pathLengthScore=pathLengthScore,
        obstacleDensity=obstacleDensity,
        obstacleDensityScore=obstacleDensityScore,
        chokepointCount=chokepointCount,
        chokepointScore=chokepointScore,
        path=pathResult.path,
        valid=valid,
    )


def calculateObstacleDensity(grid):
    totalCells = grid.shape[0] * grid.shape[1]
    obstacleCells = int((grid == OBSTACLE).sum())
    return obstacleCells / totalCells


def calculateObstacleDensityScore(obstacleDensity):
    if OBSTACLE_DENSITY == 0:
        return 0.0

    distanceFromTarget = abs(obstacleDensity - OBSTACLE_DENSITY)
    normalizedDistance = distanceFromTarget / OBSTACLE_DENSITY
    return max(0.0, 100.0 * (1.0 - normalizedDistance))


def calculatePathLengthScore(pathLength, startPosition=START_POS, goalPosition=GOAL_POS):
    minimumPathLength = calculateManhattanDistance(startPosition, goalPosition)
    if pathLength <= 0 or minimumPathLength <= 0:
        return 0.0

    pathRatio = pathLength / minimumPathLength
    normalizedDistance = abs(pathRatio - TARGET_PATH_RATIO) / TARGET_PATH_RATIO
    return max(0.0, 100.0 * (1.0 - normalizedDistance))


def countChokepoints(grid, startPosition=START_POS, goalPosition=GOAL_POS):
    chokepointCount = 0
    gridSize = grid.shape[0]

    for rowCoordinate in range(gridSize):
        for columnCoordinate in range(gridSize):
            currentPosition = (rowCoordinate, columnCoordinate)
            if currentPosition in (startPosition, goalPosition):
                continue
            if grid[currentPosition] == OBSTACLE:
                continue

            passableNeighborCount = 0
            for neighborPosition in getNeighbors(currentPosition, gridSize):
                if grid[neighborPosition] == PASSABLE:
                    passableNeighborCount += 1

            if passableNeighborCount <= 2:
                chokepointCount += 1

    return chokepointCount


def calculateChokepointScore(chokepointCount, passableCells):
    targetChokepoints = max(1, int(passableCells * TARGET_CHOKEPOINT_RATIO))
    return min(100.0, (chokepointCount / targetChokepoints) * 100.0)
