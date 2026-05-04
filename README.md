# Evolutionary Robotics: Obstacle Avoidance and Exploration

This project is a Python-based evolutionary robotics simulation. It uses the NEAT (NeuroEvolution of Augmenting Topologies) algorithm to train a population of two-wheeled differential drive robots to navigate a complex environment, avoid obstacles, and explore space autonomously.

## Project Overview

The simulation aims to overcome the "bootstrapping problem" and prevent "reward hacking." Instead of hard-coding the driving logic, each robot is controlled by a feed-forward neural network. The network takes real-time distance inputs from three simulated LIDAR sensors (0°, 90°, and 270°) and outputs velocities for the left and right motors. 

The NEAT algorithm evolves the connection weights and topology of the robots' brains over multiple generations, driven by an aggregate fitness function.

## Key Features

* **Custom 2D Physics:** Built with `pygame` and `shapely` for accurate collision detection and LIDAR ray-casting.
* **NEAT Integration:** Uses `neat-python` to manage population speciation, crossover, and mutation.
* **Aggregate Fitness Function:** Rewards forward exploration while strictly penalizing stationary spinning and wall collisions.
* **Elitism:** Protects the top two performing genomes across generations to ensure genetic stability.

## Installation

Python 3.x is required. Install the necessary dependencies using pip:
```bash
pip install pygame neat-python shapely
```

## How to Run

Execute the main script to start the simulation:

```bash
python main.py
```
The Pygame window will open and begin at Generation 0. The simulation runs with a strict 300-frame limit per generation. Generation statistics, survivor count, and remaining frames are displayed on-screen.

## Result Sumary
By Generation 15 to 20, the population evolves from random, erratic movements to optimized driving behavior. The highest-performing neural networks successfully discover the mathematically optimal driving path within the 300-frame limit, utilizing their LIDAR to safely navigate tight corridors and maximize exploration distance.
