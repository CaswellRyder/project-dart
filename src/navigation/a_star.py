"""Baseline A* search used for fitness scoring and replanning comparisons."""

from dataclasses import dataclass
from heapq import heappop, heappush

from src.config import GOAL_POS, START_POS
from src.environment.grid import OBSTACLE, getNeighbors


@dataclass(frozen=True)
class AStarResult:
    path: list[tuple[int, int]]
    cost: int
    pathExists: bool
    nodesExpanded: int


def calculateManhattanDistance(currentPosition, goalPosition):
    currentRow, currentColumn = currentPosition
    goalRow, goalColumn = goalPosition
    return abs(currentRow - goalRow) + abs(currentColumn - goalColumn)


def findAStarPath(grid, startPosition=START_POS, goalPosition=GOAL_POS):
    if grid[startPosition] == OBSTACLE or grid[goalPosition] == OBSTACLE:
        return AStarResult([], 0, False, 0)

    openHeap = []
    heappush(openHeap, (0, 0, startPosition))

    cameFrom = {}
    costSoFar = {startPosition: 0}
    visited = set()
    nodesExpanded = 0

    while openHeap:
        currentPriority, currentCost, currentPosition = heappop(openHeap)

        if currentPosition in visited:
            continue

        visited.add(currentPosition)
        nodesExpanded += 1

        if currentPosition == goalPosition:
            path = reconstructPath(cameFrom, startPosition, goalPosition)
            return AStarResult(path, currentCost, True, nodesExpanded)

        # A* expands the lowest estimated total-cost cell first.
        for neighborPosition in getNeighbors(currentPosition, grid.shape[0]):
            if grid[neighborPosition] == OBSTACLE:
                continue

            newCost = currentCost + 1
            if neighborPosition not in costSoFar or newCost < costSoFar[neighborPosition]:
                costSoFar[neighborPosition] = newCost
                priority = newCost + calculateManhattanDistance(neighborPosition, goalPosition)
                heappush(openHeap, (priority, newCost, neighborPosition))
                cameFrom[neighborPosition] = currentPosition

    return AStarResult([], 0, False, nodesExpanded)


def reconstructPath(cameFrom, startPosition, goalPosition):
    currentPosition = goalPosition
    path = [currentPosition]

    while currentPosition != startPosition:
        currentPosition = cameFrom[currentPosition]
        path.append(currentPosition)

    path.reverse()
    return path
