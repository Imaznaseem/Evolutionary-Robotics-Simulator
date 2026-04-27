import pygame
import neat
import os
from pygame.locals import QUIT
from shapely.geometry import LineString
from environment import Environment
from robot import DifferentialDriveRobot

pygame.init()
pygame.font.init()

width, height = 1200, 800 
env = Environment(width, height)
env.obstacle_walls.append((LineString([(200, 200), (600, 200)]), (0, 255, 255))) 

GEN = 0

def eval_genomes(genomes, config):
    global GEN
    GEN += 1
    
    robots = []
    nets = []
    ge = []

    for genome_id, genome in genomes:
        net = neat.nn.FeedForwardNetwork.create(genome, config)
        nets.append(net)
        robots.append(DifferentialDriveRobot(env, 100, 100, 0))
        genome.fitness = 0 
        ge.append(genome)

    screen = pygame.display.set_mode((width, height))
    
    MAX_FRAMES = 300 
    current_frame = 0

    run = True
    while run and len(robots) > 0 and current_frame < MAX_FRAMES:
        current_frame += 1

        dt = 0.1 

        for event in pygame.event.get():
            if event.type == QUIT:
                run = False
                pygame.quit()
                quit()

        for i, robot in reversed(list(enumerate(robots))): 

            forward_speed = (robot.left_motor_speed + robot.right_motor_speed) / 2.0
            if forward_speed > 0:
                ge[i].fitness += forward_speed * 0.1 
            else:
                ge[i].fitness -= 0.1

            if robot.lidar.latest_readings:
                dist_center = robot.lidar.latest_readings[0][0]
                dist_right = robot.lidar.latest_readings[90][0]
                dist_left = robot.lidar.latest_readings[270][0]

                output = nets[i].activate((dist_left, dist_center, dist_right))

                robot.left_motor_speed = output[0] * 5.0 
                robot.right_motor_speed = output[1] * 5.0

            robot.move(dt)

            if robot.collided:
                ge[i].fitness -= 10.0 
                robots.pop(i)
                nets.pop(i)
                ge.pop(i)

        screen.fill((0, 0, 0))
        env.draw(screen)
        for robot in robots:
            robot.draw(screen)
            
        font = pygame.font.SysFont("comicsansms", 30)
        text1 = font.render(f"Generation: {GEN}", True, (255, 255, 255))
        text2 = font.render(f"Survivors: {len(robots)} / 50", True, (255, 255, 255))
        text3 = font.render(f"Frames Left: {MAX_FRAMES - current_frame}", True, (255, 255, 255))
        
        screen.blit(text1, (10, 10))
        screen.blit(text2, (10, 50))
        screen.blit(text3, (10, 90))

        pygame.display.update()


def run_neat(config_path):
    config = neat.config.Config(
        neat.DefaultGenome, neat.DefaultReproduction,
        neat.DefaultSpeciesSet, neat.DefaultStagnation,
        config_path
    )

    p = neat.Population(config)

    p.add_reporter(neat.StdOutReporter(True))
    stats = neat.StatisticsReporter()
    p.add_reporter(stats)

    winner = p.run(eval_genomes, 50)
    print('\nBest genome:\n{!s}'.format(winner))

if __name__ == '__main__':
    local_dir = os.path.dirname(__file__)
    config_path = os.path.join(local_dir, 'config.txt')
    run_neat(config_path)