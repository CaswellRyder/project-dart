"""Pygame renderer for generated maps, traversal paths, and replan markers."""

import pygame

from src.config import (
    COLOR_AGENT,
    COLOR_GOAL,
    COLOR_GRID_LINE,
    COLOR_OBSTACLE,
    COLOR_PASSABLE,
    COLOR_PATH,
    COLOR_REPLAN,
    COLOR_START,
    COLOR_TEXT,
    FPS,
    GOAL_POS,
    START_POS,
    WINDOW_SIZE,
)
from src.environment.grid import OBSTACLE


def showGrid(
    grid,
    fitness=None,
    generationFound=None,
    path=None,
    dynamicNavigation=None,
    title="Project D.A.R.T. A-range",
):
    pygame.init()
    pygame.display.set_caption(title)

    gridSize = grid.shape[0]
    cellSize = max(1, WINDOW_SIZE // gridSize)
    gridPixels = cellSize * gridSize
    headerHeight = 72
    screen = pygame.display.set_mode((gridPixels, gridPixels + headerHeight))
    font = pygame.font.Font(None, 24)
    clock = pygame.time.Clock()
    path = getDisplayPath(path, dynamicNavigation)
    pathStep = 0
    animationFrame = 0

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN and event.key in (pygame.K_ESCAPE, pygame.K_q):
                running = False

        screen.fill(COLOR_PASSABLE)
        drawHeader(screen, font, fitness, generationFound, dynamicNavigation)
        startPosition = (0, 0)
        goalPosition = (grid.shape[0] - 1, grid.shape[1] - 1)
        visiblePath = path[: pathStep + 1]
        agentPosition = path[pathStep] if path else None
        discoveredObstacles = getDiscoveredObstacles(dynamicNavigation, pathStep)
        replanPositions = getReplanPositions(dynamicNavigation, pathStep)
        drawGrid(
            screen,
            grid,
            cellSize,
            headerHeight,
            startPosition,
            goalPosition,
            visiblePath,
            agentPosition,
            discoveredObstacles,
            replanPositions,
            dynamicNavigation is not None,
        )

        if path:
            animationFrame += 1
            if animationFrame % 6 == 0 and pathStep < len(path) - 1:
                pathStep += 1

        pygame.display.flip()
        clock.tick(FPS)

    pygame.quit()


def drawHeader(screen, font, fitness, generationFound, dynamicNavigation=None):
    if fitness is None:
        text = "Generated map"
    elif dynamicNavigation is not None:
        statusText = "goal reached" if dynamicNavigation.reachedGoal else "goal not reached"
        text = (
            f"A-range {statusText} | replans {len(dynamicNavigation.replanStepIndexes)} | "
            f"D* nodes {dynamicNavigation.dStarNodeExpansions} | "
            f"A* restart nodes {dynamicNavigation.fullAStarNodeExpansions}"
        )
    else:
        generationText = (
            f"generation {generationFound}"
            if generationFound is not None
            else "best candidate"
        )
        pathText = "path exists" if fitness.pathExists else "no path"
        text = (
            f"B-range {generationText} | score {fitness.score:.1f} | "
            f"path {fitness.pathLength} | density {fitness.obstacleDensity:.1%} | {pathText}"
        )

    rendered = font.render(text, True, COLOR_TEXT)
    screen.blit(rendered, (12, 24))


def drawGrid(
    screen,
    grid,
    cellSize,
    yOffset,
    startPosition=START_POS,
    goalPosition=GOAL_POS,
    visiblePath=None,
    agentPosition=None,
    discoveredObstacles=None,
    replanPositions=None,
    hideUnknownObstacles=False,
):
    gridSize = grid.shape[0]
    pathCells = set(visiblePath or [])
    discoveredObstacleCells = set(discoveredObstacles or [])
    replanCells = set(replanPositions or [])

    # Each cell is drawn directly from the final generated grid state.
    for rowCoordinate in range(gridSize):
        for columnCoordinate in range(gridSize):
            cellRect = pygame.Rect(
                columnCoordinate * cellSize,
                yOffset + rowCoordinate * cellSize,
                cellSize,
                cellSize,
            )

            if (rowCoordinate, columnCoordinate) == startPosition:
                color = COLOR_START
            elif (rowCoordinate, columnCoordinate) == goalPosition:
                color = COLOR_GOAL
            elif (rowCoordinate, columnCoordinate) == agentPosition:
                color = COLOR_AGENT
            elif (rowCoordinate, columnCoordinate) in replanCells:
                color = COLOR_REPLAN
            elif (rowCoordinate, columnCoordinate) in pathCells:
                color = COLOR_PATH
            elif (rowCoordinate, columnCoordinate) in discoveredObstacleCells:
                color = COLOR_OBSTACLE
            elif grid[rowCoordinate, columnCoordinate] == OBSTACLE and not hideUnknownObstacles:
                color = COLOR_OBSTACLE
            else:
                color = COLOR_PASSABLE

            pygame.draw.rect(screen, color, cellRect)
            pygame.draw.rect(screen, COLOR_GRID_LINE, cellRect, 1)


def getDisplayPath(path, dynamicNavigation):
    if dynamicNavigation is not None:
        return dynamicNavigation.traversalPath
    return path or []


def getDiscoveredObstacles(dynamicNavigation, pathStep):
    if dynamicNavigation is None:
        return []

    discoveredObstacles = []
    for stepIndex in range(min(pathStep + 1, len(dynamicNavigation.discoveredObstaclesByStep))):
        discoveredObstacles.extend(dynamicNavigation.discoveredObstaclesByStep[stepIndex])

    return discoveredObstacles


def getReplanPositions(dynamicNavigation, pathStep):
    if dynamicNavigation is None:
        return []

    replanPositions = []
    for stepIndex in dynamicNavigation.replanStepIndexes:
        if stepIndex <= pathStep and stepIndex < len(dynamicNavigation.traversalPath):
            replanPositions.append(dynamicNavigation.traversalPath[stepIndex])

    return replanPositions
