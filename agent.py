# agent.py
from collections import deque
import heapq
import random

class SearchAgent:
    """A simple agent that tries to move around systematically to clear the grid."""
    def bfs_search(self,start,goal,grid_size,walls):
         
         frontier = deque([(start, [])])
         reached = {start}

         while frontier:
             state, path = frontier.popleft()

             if state == goal:
                return path

             x, y = state

             neighbors = [
             ((x, y + 1), 'Up'),
             ((x, y - 1), 'Down'),
             ((x - 1, y), 'Left'),
             ((x + 1, y), 'Right')
            ]

             for next_state, action in neighbors:
              nx, ny = next_state

              if (0 <= nx < grid_size[0] and
                0 <= ny < grid_size[1] and
                next_state not in walls and
                next_state not in reached):

                reached.add(next_state)
                frontier.append(
                    (next_state, path + [action])
                )

         return []
    def dfs_search(self,start,goal,grid_size,walls):
       frontier = [(start,[])]
       reached = {start}

       while frontier:
             state, path = frontier.pop()

             if state == goal:
                return path

             x, y = state

             neighbors = [
             ((x, y + 1), 'Up'),
             ((x, y - 1), 'Down'),
             ((x - 1, y), 'Left'),
             ((x + 1, y), 'Right')
            ]

             for next_state, action in neighbors:
              nx, ny = next_state

              if (0 <= nx < grid_size[0] and
                0 <= ny < grid_size[1] and
                next_state not in walls and
                next_state not in reached):

                reached.add(next_state)
                frontier.append(
                    (next_state, path + [action])
                )

       return []
    def ucs_search(self, start, goal, grid_size, walls):

     frontier = []
     heapq.heappush(frontier, (0, start, []))

     reached = {start: 0}

     while frontier:
        cost, state, path = heapq.heappop(frontier)
        print("UCS exploring:", state, "cost:", cost)

        if state == goal:
            return path

        x, y = state

        neighbors = [
            ((x, y + 1), 'Up'),
            ((x, y - 1), 'Down'),
            ((x - 1, y), 'Left'),
            ((x + 1, y), 'Right')
        ]

        for next_state, action in neighbors:
            nx, ny = next_state

            if (0 <= nx < grid_size[0] and
                0 <= ny < grid_size[1] and
                next_state not in walls):

                new_cost = cost + 1

                if (next_state not in reached or
                    new_cost < reached[next_state]):

                    reached[next_state] = new_cost

                    heapq.heappush(
                        frontier,
                        (new_cost, next_state, path + [action])
                    )

     return []

    
        

    def __init__(self):
        self.plan =[]
        self.active_algo='DFS'

    def sense_and_act(self, percept: dict) -> str:
       if not self.plan:
        start = tuple(percept['agent_pos'])
        grid_size = percept['grid_size']
        walls = set(tuple(w) for w in percept['walls'])
        food = [tuple(f) for f in percept['all_food']]

        if not food:
            return 'Up'

        goal = food[0]

        if self.active_algo == 'BFS':
            self.plan = self.bfs_search(
                start,
                goal,
                grid_size,
                walls
            )

        elif self.active_algo == 'DFS':
            self.plan = self.dfs_search(
                start,
                goal,
                grid_size,
                walls
            )

        elif self.active_algo == 'UCS':
            self.plan = self.ucs_search(
                start,
                goal,
                grid_size,
                walls
            )

        if self.plan:
         return self.plan.pop(0)

        return 'Up'  