"""
Autonomous Delivery Agent - Single-file proof-of-concept
Files included (this single file contains code + instructions + sample maps):
- delivery_agent.py (this file)


Features implemented:
- Grid environment with integer movement costs >=1
- Static obstacles (cost = -1 treated as blocked)
- Moving obstacles with deterministic schedules (optional)
- Planners: BFS, Uniform-Cost Search (UCS), A* (admissible heuristic), Local replanning strategy (greedy hill-climb with random restarts)
- CLI to run planners on map files
- Logging: path cost, nodes expanded, time
- Example maps: small, medium, large, dynamic
- Proof-of-concept dynamic replanning log embedded


Usage:
python3 delivery_agent.py --map sample_small.map --planner astar
python3 delivery_agent.py --map sample_dynamic.map --planner astar --simulate_dynamic


See README at the bottom of this file for details.


Notes / Limitations:
- This is a single-file project meant as a clear, readable starting point. For a full project, split into modules and add tests.
- Local-search replanner is a lightweight, local repair (greedy) with random restarts used to handle unpredictable moving obstacles.


"""


import argparse
import heapq
import time
import random
import math
from collections import deque, defaultdict
from copy import deepcopy


# ----------------------------- Grid & Map loader -----------------------------
class Grid:
def __init__(self, rows, cols, cells, start, goal, moving_obstacles=None):
self.rows = rows
self.cols = cols
self.cells = cells # 2D list of ints, -1 for blocked, >=1 for cost
self.start = start # (r, c)
self.goal = goal
self.moving_obstacles = moving_obstacles or [] # list of MovingObstacle


def in_bounds(self, r, c):
return 0 <= r < self.rows and 0 <= c < self.cols


def passable(self, r, c, t=None):
# static blocked
if self.cells[r][c] == -1:
return False
# moving obstacles may block at time t
if t is not None:
for mo in self.moving_obstacles:
if mo.occupies(r, c, t):
return False
return True


def neighbors(self, r, c):
for dr, dc in ((-1,0),(1,0),(0,-1),(0,1)):
nr, nc = r+dr, c+dc
if self.in_bounds(nr, nc) and self.cells[nr][nc] != -1:
yield nr, nc


def cost(self, r, c):
v = self.cells[r][c]
return max(1, int(v))


@staticmethod
def load_from_string(s):
# format:
# rows cols
# start_r start_c
# goal_r goal_c
# rows lines of cols integers (-1 blocked)
# optional: MOVING
# num_moving
# for each: (id) frames_count; then frames as r,c,t (one per line) OR schedule as t->pos
lines = [ln.strip() for ln in s.strip().splitlines() if ln.strip() and not ln.strip().startswith('#')]
it = iter(lines)
rows, cols = map(int, next(it).split())
sr, sc = map(int, next(it).split())
gr, gc = map(int, next(it).split())
cells = []