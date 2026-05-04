"""Single-agent D* Lite simulation with local obstacle discovery and replanning."""

from dataclasses import dataclass
from heapq import heappop, heappush

import numpy

from src.config import DYNAMIC_REVEAL_RADIUS, GOAL_POS, START_POS
from src.environment.grid import OBSTACLE, PASSABLE, getNeighbors, pinStartAndGoal
from src.navigation.a_star import calculateManhattanDistance, findAStarPath


INFINITY = float("inf")


@dataclass(frozen=True)
class DynamicNavigationResult:
    reachedGoal: bool
    traversalPath: list[tuple[int, int]]
    discoveredObstaclesByStep: list[list[tuple[int, int]]]
    replanStepIndexes: list[int]
    stepsTaken: int
    dStarNodeExpansions: int
    fullAStarNodeExpansions: int
    finalKnownGrid: numpy.ndarray


class DStarLite:
    def __init__(self, knownGrid, startPosition=START_POS, goalPosition=GOAL_POS):
        self.knownGrid = knownGrid.copy()
        self.gridSize = knownGrid.shape[0]
        self.startPosition = startPosition
        self.goalPosition = goalPosition
        self.keyModifier = 0
        self.queueCounter = 0
        self.openHeap = []
        self.openKeys = {}
        self.gValues = {}
        self.rhsValues = {goalPosition: 0}
        self.nodeExpansions = 0

        self.insertOpenPosition(goalPosition)
        self.computeShortestPath()

    def getGValue(self, position):
        return self.gValues.get(position, INFINITY)

    def setGValue(self, position, value):
        if value == INFINITY:
            self.gValues.pop(position, None)
        else:
            self.gValues[position] = value

    def getRhsValue(self, position):
        return self.rhsValues.get(position, INFINITY)

    def setRhsValue(self, position, value):
        if value == INFINITY:
            self.rhsValues.pop(position, None)
        else:
            self.rhsValues[position] = value

    def calculateKey(self, position):
        bestKnownValue = min(self.getGValue(position), self.getRhsValue(position))
        return (
            bestKnownValue
            + calculateManhattanDistance(self.startPosition, position)
            + self.keyModifier,
            bestKnownValue,
        )

    def insertOpenPosition(self, position):
        key = self.calculateKey(position)
        self.queueCounter += 1
        self.openKeys[position] = key
        heappush(self.openHeap, (key[0], key[1], self.queueCounter, position))

    def removeOpenPosition(self, position):
        self.openKeys.pop(position, None)

    def getTopKey(self):
        while self.openHeap:
            keyOne, keyTwo, queueIndex, position = self.openHeap[0]
            storedKey = self.openKeys.get(position)
            if storedKey == (keyOne, keyTwo):
                return storedKey
            heappop(self.openHeap)

        return (INFINITY, INFINITY)

    def popOpenPosition(self):
        while self.openHeap:
            keyOne, keyTwo, queueIndex, position = heappop(self.openHeap)
            storedKey = self.openKeys.get(position)
            if storedKey == (keyOne, keyTwo):
                self.removeOpenPosition(position)
                return position, storedKey

        return None, (INFINITY, INFINITY)

    def isKeyLess(self, firstKey, secondKey):
        return firstKey[0] < secondKey[0] or (
            firstKey[0] == secondKey[0] and firstKey[1] < secondKey[1]
        )

    def calculateTransitionCost(self, currentPosition, nextPosition):
        if self.knownGrid[currentPosition] == OBSTACLE:
            return INFINITY
        if self.knownGrid[nextPosition] == OBSTACLE:
            return INFINITY
        return 1

    def updateVertex(self, position):
        if position != self.goalPosition:
            bestSuccessorCost = INFINITY

            if self.knownGrid[position] != OBSTACLE:
                for successorPosition in getNeighbors(position, self.gridSize):
                    transitionCost = self.calculateTransitionCost(position, successorPosition)
                    successorCost = transitionCost + self.getGValue(successorPosition)
                    bestSuccessorCost = min(bestSuccessorCost, successorCost)

            self.setRhsValue(position, bestSuccessorCost)

        self.removeOpenPosition(position)
        if self.getGValue(position) != self.getRhsValue(position):
            self.insertOpenPosition(position)

    def computeShortestPath(self):
        while (
            self.isKeyLess(self.getTopKey(), self.calculateKey(self.startPosition))
            or self.getRhsValue(self.startPosition) != self.getGValue(self.startPosition)
        ):
            currentPosition, oldKey = self.popOpenPosition()
            if currentPosition is None:
                break

            newKey = self.calculateKey(currentPosition)
            if self.isKeyLess(oldKey, newKey):
                self.insertOpenPosition(currentPosition)
            elif self.getGValue(currentPosition) > self.getRhsValue(currentPosition):
                self.setGValue(currentPosition, self.getRhsValue(currentPosition))
                self.nodeExpansions += 1

                for predecessorPosition in getNeighbors(currentPosition, self.gridSize):
                    self.updateVertex(predecessorPosition)
            else:
                self.setGValue(currentPosition, INFINITY)
                self.nodeExpansions += 1
                self.updateVertex(currentPosition)

                for predecessorPosition in getNeighbors(currentPosition, self.gridSize):
                    self.updateVertex(predecessorPosition)

    def updateObstacleCells(self, obstaclePositions):
        affectedPositions = set()

        for obstaclePosition in obstaclePositions:
            if obstaclePosition in (self.startPosition, self.goalPosition):
                continue
            if self.knownGrid[obstaclePosition] == OBSTACLE:
                continue

            self.knownGrid[obstaclePosition] = OBSTACLE
            affectedPositions.add(obstaclePosition)
            affectedPositions.update(getNeighbors(obstaclePosition, self.gridSize))

        if not affectedPositions:
            return 0

        previousExpansionCount = self.nodeExpansions
        for affectedPosition in affectedPositions:
            self.updateVertex(affectedPosition)

        self.computeShortestPath()
        return self.nodeExpansions - previousExpansionCount

    def moveStart(self, nextPosition):
        previousStartPosition = self.startPosition
        self.keyModifier += calculateManhattanDistance(previousStartPosition, nextPosition)
        self.startPosition = nextPosition
        self.computeShortestPath()

    def getNextStep(self):
        self.computeShortestPath()

        if self.getRhsValue(self.startPosition) == INFINITY:
            return None

        bestPosition = None
        bestScore = INFINITY

        for neighborPosition in getNeighbors(self.startPosition, self.gridSize):
            if self.knownGrid[neighborPosition] == OBSTACLE:
                continue

            transitionCost = self.calculateTransitionCost(self.startPosition, neighborPosition)
            neighborScore = transitionCost + self.getGValue(neighborPosition)
            if neighborScore < bestScore:
                bestScore = neighborScore
                bestPosition = neighborPosition

        return bestPosition


def simulateDynamicNavigation(
    actualGrid,
    startPosition=START_POS,
    goalPosition=GOAL_POS,
    revealRadius=DYNAMIC_REVEAL_RADIUS,
):
    knownGrid = numpy.zeros(actualGrid.shape, dtype=numpy.uint8)
    knownGrid = pinStartAndGoal(knownGrid, startPosition, goalPosition)
    navigator = DStarLite(knownGrid, startPosition, goalPosition)
    maxSteps = actualGrid.shape[0] * actualGrid.shape[1] * 4

    traversalPath = [startPosition]
    discoveredObstaclesByStep = []
    replanStepIndexes = []
    fullAStarNodeExpansions = 0

    initialDiscoveries = revealObstacles(actualGrid, navigator, startPosition, revealRadius)
    discoveredObstaclesByStep.append(initialDiscoveries)
    if initialDiscoveries:
        replanStepIndexes.append(0)
        fullAStarNodeExpansions += findAStarPath(
            navigator.knownGrid,
            startPosition,
            goalPosition,
        ).nodesExpanded

    currentPosition = startPosition
    while currentPosition != goalPosition and len(traversalPath) <= maxSteps:
        nextPosition = navigator.getNextStep()
        if nextPosition is None:
            break

        if actualGrid[nextPosition] == OBSTACLE:
            discoveries = navigator.updateObstacleCells([nextPosition])
            discoveredObstaclesByStep.append([nextPosition])
            replanStepIndexes.append(len(traversalPath) - 1)
            fullAStarNodeExpansions += findAStarPath(
                navigator.knownGrid,
                currentPosition,
                goalPosition,
            ).nodesExpanded
            continue

        navigator.moveStart(nextPosition)
        currentPosition = nextPosition
        traversalPath.append(currentPosition)

        discoveredObstacles = revealObstacles(actualGrid, navigator, currentPosition, revealRadius)
        discoveredObstaclesByStep.append(discoveredObstacles)
        if discoveredObstacles:
            replanStepIndexes.append(len(traversalPath) - 1)
            fullAStarNodeExpansions += findAStarPath(
                navigator.knownGrid,
                currentPosition,
                goalPosition,
            ).nodesExpanded

    return DynamicNavigationResult(
        reachedGoal=currentPosition == goalPosition,
        traversalPath=traversalPath,
        discoveredObstaclesByStep=discoveredObstaclesByStep,
        replanStepIndexes=replanStepIndexes,
        stepsTaken=max(0, len(traversalPath) - 1),
        dStarNodeExpansions=navigator.nodeExpansions,
        fullAStarNodeExpansions=fullAStarNodeExpansions,
        finalKnownGrid=navigator.knownGrid.copy(),
    )


def revealObstacles(actualGrid, navigator, currentPosition, revealRadius):
    discoveredObstacles = []

    for revealPosition in getRevealPositions(currentPosition, actualGrid.shape[0], revealRadius):
        if actualGrid[revealPosition] == OBSTACLE and navigator.knownGrid[revealPosition] == PASSABLE:
            discoveredObstacles.append(revealPosition)

    navigator.updateObstacleCells(discoveredObstacles)
    return discoveredObstacles


def getRevealPositions(currentPosition, gridSize, revealRadius):
    currentRow, currentColumn = currentPosition
    revealPositions = []

    for rowOffset in range(-revealRadius, revealRadius + 1):
        for columnOffset in range(-revealRadius, revealRadius + 1):
            if abs(rowOffset) + abs(columnOffset) > revealRadius:
                continue

            rowCoordinate = currentRow + rowOffset
            columnCoordinate = currentColumn + columnOffset
            if 0 <= rowCoordinate < gridSize and 0 <= columnCoordinate < gridSize:
                revealPositions.append((rowCoordinate, columnCoordinate))

    return revealPositions
