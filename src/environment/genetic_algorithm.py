from dataclasses import dataclass

import numpy

from src.config import (
    CROSSOVER_RATE,
    GENERATIONS,
    GOAL_POS,
    GRID_SIZE,
    MUTATION_RATE,
    OBSTACLE_DENSITY,
    POPULATION_SIZE,
    RANDOM_SEED,
    START_POS,
    TOURNAMENT_SIZE,
)
from src.environment.fitness import FitnessResult, evaluateCRangeFitness
from src.environment.grid import (
    chromosomeToGrid,
    createRandomGrid,
    gridToChromosome,
    pinStartAndGoal,
)


@dataclass(frozen=True)
class GenerationStats:
    generation: int
    bestFitness: FitnessResult
    meanScore: float
    validCount: int


@dataclass
class GeneticAlgorithmRunResult:
    grid: numpy.ndarray
    fitness: FitnessResult
    generationFound: int | None
    history: list[GenerationStats]


class GeneticMapGenerator:
    def __init__(
        self,
        gridSize=GRID_SIZE,
        populationSize=POPULATION_SIZE,
        generations=GENERATIONS,
        obstacleDensity=OBSTACLE_DENSITY,
        mutationRate=MUTATION_RATE,
        crossoverRate=CROSSOVER_RATE,
        tournamentSize=TOURNAMENT_SIZE,
        startPosition=START_POS,
        goalPosition=GOAL_POS,
        seed=RANDOM_SEED,
    ):
        self.gridSize = gridSize
        self.populationSize = populationSize
        self.generations = generations
        self.obstacleDensity = obstacleDensity
        self.mutationRate = mutationRate
        self.crossoverRate = crossoverRate
        self.tournamentSize = tournamentSize
        self.startPosition = startPosition
        self.goalPosition = goalPosition
        self.randomGenerator = numpy.random.default_rng(seed)

        self.startIndex = startPosition[0] * gridSize + startPosition[1]
        self.goalIndex = goalPosition[0] * gridSize + goalPosition[1]

    def initializePopulation(self):
        # Initial population gives the genetic algorithm diverse maps to evolve.
        return [
            gridToChromosome(
                createRandomGrid(
                    gridSize=self.gridSize,
                    obstacleDensity=self.obstacleDensity,
                    startPosition=self.startPosition,
                    goalPosition=self.goalPosition,
                    randomGenerator=self.randomGenerator,
                )
            )
            for populationIndex in range(self.populationSize)
        ]

    def evaluatePopulation(self, population):
        evaluated = []
        for chromosome in population:
            grid = chromosomeToGrid(
                chromosome,
                self.gridSize,
                self.startPosition,
                self.goalPosition,
            )
            evaluated.append(
                (
                    chromosome,
                    evaluateCRangeFitness(grid, self.startPosition, self.goalPosition),
                )
            )
        return evaluated

    def tournamentSelect(self, evaluatedPopulation):
        # Tournament selection keeps stronger maps without needing scaled probabilities.
        tournamentCount = min(self.tournamentSize, len(evaluatedPopulation))
        selectedIndexes = self.randomGenerator.choice(
            len(evaluatedPopulation),
            size=tournamentCount,
            replace=False,
        )
        competitors = [evaluatedPopulation[index] for index in selectedIndexes]
        winningCandidate = max(competitors, key=lambda evaluatedCandidate: evaluatedCandidate[1].score)
        return winningCandidate[0].copy()

    def crossover(self, parentOne, parentTwo):
        if self.randomGenerator.random() >= self.crossoverRate:
            return parentOne.copy(), parentTwo.copy()

        # Single-point crossover combines sections from two parent maps.
        splitIndex = int(self.randomGenerator.integers(1, len(parentOne)))
        childOne = numpy.concatenate((parentOne[:splitIndex], parentTwo[splitIndex:]))
        childTwo = numpy.concatenate((parentTwo[:splitIndex], parentOne[splitIndex:]))
        return childOne, childTwo

    def mutate(self, chromosome):
        # Bit-flip mutation explores new obstacle layouts while preserving start and goal.
        mutationMask = self.randomGenerator.random(len(chromosome)) < self.mutationRate
        mutationMask[self.startIndex] = False
        mutationMask[self.goalIndex] = False

        mutated = chromosome.copy()
        mutated[mutationMask] = 1 - mutated[mutationMask]
        mutated[self.startIndex] = 0
        mutated[self.goalIndex] = 0
        return mutated

    def nextGeneration(self, evaluatedPopulation):
        # Elitism carries the best map forward so progress is not lost.
        bestCandidate = max(
            evaluatedPopulation,
            key=lambda evaluatedCandidate: evaluatedCandidate[1].score,
        )
        bestChromosome = bestCandidate[0]
        nextPopulation = [bestChromosome.copy()]

        while len(nextPopulation) < self.populationSize:
            parentOne = self.tournamentSelect(evaluatedPopulation)
            parentTwo = self.tournamentSelect(evaluatedPopulation)
            childOne, childTwo = self.crossover(parentOne, parentTwo)

            nextPopulation.append(self.mutate(childOne))
            if len(nextPopulation) < self.populationSize:
                nextPopulation.append(self.mutate(childTwo))

        return nextPopulation

    def run(self):
        population = self.initializePopulation()
        history = []
        bestGrid = None
        bestFitness = None
        generationFound = None

        for generation in range(self.generations + 1):
            evaluated = self.evaluatePopulation(population)
            bestChromosome, generationBestFitness = max(
                evaluated,
                key=lambda evaluatedCandidate: evaluatedCandidate[1].score,
            )
            scores = [evaluatedCandidate[1].score for evaluatedCandidate in evaluated]
            validCount = sum(1 for evaluatedCandidate in evaluated if evaluatedCandidate[1].valid)

            history.append(
                GenerationStats(
                    generation=generation,
                    bestFitness=generationBestFitness,
                    meanScore=float(numpy.mean(scores)),
                    validCount=validCount,
                )
            )

            if bestFitness is None or generationBestFitness.score > bestFitness.score:
                bestGrid = chromosomeToGrid(
                    bestChromosome,
                    self.gridSize,
                    self.startPosition,
                    self.goalPosition,
                )
                bestFitness = generationBestFitness

            if generationBestFitness.valid:
                # C-range is complete once every open cell is connected and the goal is reachable.
                bestGrid = chromosomeToGrid(
                    bestChromosome,
                    self.gridSize,
                    self.startPosition,
                    self.goalPosition,
                )
                bestFitness = generationBestFitness
                generationFound = generation
                break

            population = self.nextGeneration(evaluated)

        if bestGrid is None or bestFitness is None:
            raise RuntimeError("Genetic algorithm did not produce any candidate grids.")

        pinStartAndGoal(bestGrid, self.startPosition, self.goalPosition)
        return GeneticAlgorithmRunResult(
            grid=bestGrid,
            fitness=bestFitness,
            generationFound=generationFound,
            history=history,
        )
