from dataclasses import dataclass

from src.config import GOAL_POS, START_POS
from src.environment.connectivity import (
    connectivityRatio,
    floodFill,
    isGoalReachable,
    isValidCRangeGrid,
)
from src.environment.grid import PASSABLE


@dataclass(frozen=True)
class FitnessResult:
    score: float
    connectivity: float
    pathExists: bool
    reachableCells: int
    passableCells: int
    valid: bool


def evaluateCRangeFitness(grid, startPosition=START_POS, goalPosition=GOAL_POS):
    # Fitness for C-range: reward connected open space and start-goal solvability.
    reachableCells = floodFill(grid, startPosition)
    passableCells = int((grid == PASSABLE).sum())
    connectivity = connectivityRatio(grid, startPosition)
    pathExists = isGoalReachable(grid, startPosition, goalPosition)
    valid = isValidCRangeGrid(grid, startPosition, goalPosition)

    # C-range heavily rewards maps that are fully connected and solvable.
    score = connectivity * 100.0
    if pathExists:
        score += 100.0
    if valid:
        score += 1000.0

    return FitnessResult(
        score=score,
        connectivity=connectivity,
        pathExists=pathExists,
        reachableCells=len(reachableCells),
        passableCells=passableCells,
        valid=valid,
    )
