import pygame

from src.config import (
    COLOR_GOAL,
    COLOR_GRID_LINE,
    COLOR_OBSTACLE,
    COLOR_PASSABLE,
    COLOR_START,
    COLOR_TEXT,
    FPS,
    GOAL_POS,
    START_POS,
    WINDOW_SIZE,
)
from src.environment.grid import OBSTACLE


def showGrid(grid, fitness=None, generationFound=None, title="Project D.A.R.T. C-range"):
    pygame.init()
    pygame.display.set_caption(title)

    gridSize = grid.shape[0]
    cellSize = max(1, WINDOW_SIZE // gridSize)
    gridPixels = cellSize * gridSize
    headerHeight = 72
    screen = pygame.display.set_mode((gridPixels, gridPixels + headerHeight))
    font = pygame.font.Font(None, 24)
    clock = pygame.time.Clock()

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN and event.key in (pygame.K_ESCAPE, pygame.K_q):
                running = False

        screen.fill(COLOR_PASSABLE)
        drawHeader(screen, font, fitness, generationFound)
        startPosition = (0, 0)
        goalPosition = (grid.shape[0] - 1, grid.shape[1] - 1)
        drawGrid(screen, grid, cellSize, headerHeight, startPosition, goalPosition)

        pygame.display.flip()
        clock.tick(FPS)

    pygame.quit()


def drawHeader(screen, font, fitness, generationFound):
    if fitness is None:
        text = "Generated map"
    else:
        generationText = (
            f"generation {generationFound}"
            if generationFound is not None
            else "best candidate"
        )
        pathText = "path exists" if fitness.pathExists else "no path"
        text = (
            f"C-range {generationText} | score {fitness.score:.1f} | "
            f"connectivity {fitness.connectivity:.2%} | {pathText}"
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
):
    gridSize = grid.shape[0]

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
            elif grid[rowCoordinate, columnCoordinate] == OBSTACLE:
                color = COLOR_OBSTACLE
            else:
                color = COLOR_PASSABLE

            pygame.draw.rect(screen, color, cellRect)
            pygame.draw.rect(screen, COLOR_GRID_LINE, cellRect, 1)
