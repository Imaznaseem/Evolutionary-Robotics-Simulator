import pygame
from pygame.locals import QUIT, KEYDOWN
from shapely.geometry import LineString
from environment import Environment
from robot import DifferentialDriveRobot

USE_VISUALIZATION = True
PAUSE = False
pygame.init()

width, height = 1200, 800 
env = Environment(width, height)

# --- EXERCISE 3: COMPLEX ENVIRONMENT ---
# Let's build a "house" with a hallway and a room inside the simulator!
env.obstacle_walls.append((LineString([(200, 200), (600, 200)]), (0, 255, 255))) # Top wall
env.obstacle_walls.append((LineString([(200, 200), (200, 500)]), (0, 255, 255))) # Left wall
env.obstacle_walls.append((LineString([(200, 500), (400, 500)]), (0, 255, 255))) # Bottom wall
env.obstacle_walls.append((LineString([(600, 200), (600, 350)]), (0, 255, 255))) # Right wall (with a door gap!)
env.obstacle_walls.append((LineString([(800, 400), (1000, 600)]), (255, 100, 0))) # Angled obstacle

robot_timestep = 0.1 

# Start the robot outside the rooms
robot = DifferentialDriveRobot(env, 100, 100, 0)

screen = pygame.display.set_mode((width, height))
pygame.display.set_caption("Exercise 3: Roomba Explorer")

def main():
    global USE_VISUALIZATION, PAUSE
    start_time = pygame.time.get_ticks()

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == QUIT:
                running = False
            if event.type == KEYDOWN:
                if event.key == pygame.K_h:
                    USE_VISUALIZATION = not USE_VISUALIZATION
                if event.key == pygame.K_SPACE:
                    PAUSE = not PAUSE

        if not PAUSE:
            robot.move(robot_timestep)

        if USE_VISUALIZATION:
            screen.fill((0, 0, 0))
            env.draw(screen)
            robot.draw(screen)

            if robot.collided:
                drawBoom()

            pygame.display.flip()
            pygame.display.update()

    pygame.quit()

def drawBoom():
    font = pygame.font.SysFont("comicsansms", 172)
    text_surface = font.render('BOOM', True, (255, 0, 0))
    text_rect = text_surface.get_rect(center=(width/2, height/2))
    screen.blit(text_surface, text_rect)

if __name__ == "__main__":
    main()