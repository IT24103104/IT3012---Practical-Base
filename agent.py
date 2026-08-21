from collections import deque
import heapq
import random
import math


class SearchAgent:

    # =========================
    # A* Search
    # =========================
    def astar_search(self, start_pos, goal_pos, walls, grid_size, heuristic_type='manhattan'):
        priority_queue = []
        reached_states = set()

        if heuristic_type == 'manhattan':
            h_cost = self.manhattan_distance(start_pos, goal_pos)
        else:
            h_cost = self.euclidean_distance(start_pos, goal_pos)

        f_cost = h_cost

        heapq.heappush(
            priority_queue,
            (f_cost, 0, start_pos, [])
        )

        while priority_queue:
            f_cost, g_cost, current_pos, path_taken = heapq.heappop(priority_queue)

            if current_pos == goal_pos:
                return path_taken

            if current_pos in reached_states:
                continue

            reached_states.add(current_pos)

            directions = [
                (-1, 0, 'Left'),
                (1, 0, 'Right'),
                (0, -1, 'Down'),
                (0, 1, 'Up')
            ]

            for dx, dy, action in directions:

                new_pos = (
                    current_pos[0] + dx,
                    current_pos[1] + dy
                )

                if not (0 <= new_pos[0] < grid_size[0] and
                        0 <= new_pos[1] < grid_size[1]):
                    continue

                if new_pos in walls:
                    continue

                if new_pos in reached_states:
                    continue

                new_g_cost = g_cost + 1

                if heuristic_type == 'manhattan':
                    new_h_cost = self.manhattan_distance(
                        new_pos,
                        goal_pos
                    )
                else:
                    new_h_cost = self.euclidean_distance(
                        new_pos,
                        goal_pos
                    )

                new_f_cost = new_g_cost + new_h_cost

                new_path = path_taken + [action]

                heapq.heappush(
                    priority_queue,
                    (new_f_cost, new_g_cost, new_pos, new_path)
                )

        return []

    # =========================
    # Heuristic Functions
    # =========================
    def manhattan_distance(self, pos, goal):
        return abs(pos[0] - goal[0]) + abs(pos[1] - goal[1])

    def euclidean_distance(self, pos, goal):
        return math.sqrt(
            (pos[0] - goal[0])**2 +
            (pos[1] - goal[1])**2
        )

    # =========================
    # BFS Search
    # =========================
    def bfs_search(self, start, goal, grid_size, walls):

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

    # =========================
    # DFS Search
    # =========================
    def dfs_search(self, start, goal, grid_size, walls):

        frontier = [(start, [])]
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

    # =========================
    # UCS Search
    # =========================
    def ucs_search(self, start, goal, grid_size, walls):

        frontier = []

        heapq.heappush(
            frontier,
            (0, start, [])
        )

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
                            (
                                new_cost,
                                next_state,
                                path + [action]
                            )
                        )

        return []

    # =========================
    # Constructor
    # =========================
    def __init__(self):

        self.plan = []

        # Change this to:
        # 'BFS'
        # 'DFS'
        # 'UCS'
        # 'ASTAR'

        self.active_algo = 'ASTAR'

    # =========================
    # Sense and Act
    # =========================
    def sense_and_act(self, percept: dict) -> str:

        if not self.plan:

            start = tuple(percept['agent_pos'])

            grid_size = percept['grid_size']

            walls = set(
                tuple(w)
                for w in percept['walls']
            )

            food = [
                tuple(f)
                for f in percept['all_food']
            ]

            if not food:
                return 'Up'

            goal = food[0]

            # -------------------------
            # BFS
            # -------------------------
            if self.active_algo == 'BFS':

                self.plan = self.bfs_search(
                    start,
                    goal,
                    grid_size,
                    walls
                )

            # -------------------------
            # DFS
            # -------------------------
            elif self.active_algo == 'DFS':

                self.plan = self.dfs_search(
                    start,
                    goal,
                    grid_size,
                    walls
                )

            # -------------------------
            # UCS
            # -------------------------
            elif self.active_algo == 'UCS':

                self.plan = self.ucs_search(
                    start,
                    goal,
                    grid_size,
                    walls
                )

            # -------------------------
            # A*
            # -------------------------
            elif self.active_algo == 'ASTAR':

                self.plan = self.astar_search(
                    start,
                    goal,
                    walls,
                    grid_size,
                    'manhattan'
                )

        if self.plan:
            return self.plan.pop(0)

        return 'Up'