from pyamaze import maze, agent, COLOR
import time
import random
from tabulate import tabulate

def distance(cell1, cell2):
    x1, y1 = cell1
    x2, y2 = cell2
    return abs(x1 - x2) + abs(y1 - y2)

# BFS (Uninformed)
def BFS(m, start, goal):
    frontier = [start]
    explored = [start]
    path = {}
    while frontier:
        currCell = frontier.pop(0)
        if currCell == goal:
            break
        for d in 'ESNW':
            if m.maze_map[currCell][d]:
                if d == 'E':
                    nextCell = (currCell[0], currCell[1] + 1)
                elif d == 'W':
                    nextCell = (currCell[0], currCell[1] - 1)
                elif d == 'S':
                    nextCell = (currCell[0] + 1, currCell[1])
                elif d == 'N':
                    nextCell = (currCell[0] - 1, currCell[1])
                if nextCell in explored:
                    continue
                frontier.append(nextCell)
                explored.append(nextCell)
                path[nextCell] = currCell
    path_list = []
    cell = goal
    if cell in path:
        path_list.append(cell)
        while cell != start:
            cell = path[cell]
            path_list.append(cell)
        path_list.reverse()
    cost = len(path_list) - 1 if path_list else 0
    return path_list, cost, len(explored)

# DFS (Uninformed)
def DFS(m, start, goal):
    frontier = [start]
    explored = []
    path_list = []
    while frontier:
        currCell = frontier.pop()
        if currCell in explored:
            continue
        explored.append(currCell)
        path_list.append(currCell)
        if currCell == goal:
            break
        for d in 'ESNW':
            if m.maze_map[currCell][d]:
                if d == 'E':
                    nextCell = (currCell[0], currCell[1] + 1)
                elif d == 'W':
                    nextCell = (currCell[0], currCell[1] - 1)
                elif d == 'S':
                    nextCell = (currCell[0] + 1, currCell[1])
                elif d == 'N':
                    nextCell = (currCell[0] - 1, currCell[1])
                if nextCell not in explored and nextCell not in frontier:
                    frontier.append(nextCell)
    if path_list[-1] != goal:
        path_list = []
    cost = len(path_list) - 1 if path_list else 0
    return path_list, cost, len(explored)

# DLS (Uninformed)
def DLS(m, start, goal, limit):
    frontier = [(start, 0)]
    explored = set()
    path = {}
    while frontier:
        currCell, depth = frontier.pop()
        if currCell == goal:
            break
        if depth >= limit:
            continue
        if currCell not in explored:
            explored.add(currCell)
            for d in 'ESNW':
                if m.maze_map[currCell][d]:
                    if d == 'E':
                        nextCell = (currCell[0], currCell[1] + 1)
                    elif d == 'W':
                        nextCell = (currCell[0], currCell[1] - 1)
                    elif d == 'S':
                        nextCell = (currCell[0] + 1, currCell[1])
                    elif d == 'N':
                        nextCell = (currCell[0] - 1, currCell[1])
                    if nextCell not in explored:
                        frontier.append((nextCell, depth + 1))
                        path[nextCell] = currCell
    path_list = []
    cell = goal
    if cell in path:
        path_list.append(cell)
        while cell != start:
            cell = path[cell]
            path_list.append(cell)
        path_list.reverse()
    cost = len(path_list) - 1 if path_list else 0
    return path_list, cost, len(explored)

# IDDFS (Uninformed)
def IDDFS(m, start, goal):
    depth = 0
    max_depth = 100
    total_explored = 0
    while depth <= max_depth:
        path_list, cost, explored_count = DLS(m, start, goal, depth)
        total_explored += explored_count
        if path_list:
            return path_list, cost, total_explored
        depth += 1
    return [], 0, total_explored

# UCS (Uninformed)
def UCS(m, start, goal):
    frontier = [(0, start)]
    explored = set()
    path = {}
    cost = {start: 0}
    while frontier:
        frontier.sort()
        curr_cost, currCell = frontier.pop(0)
        if currCell == goal:
            break
        if currCell not in explored:
            explored.add(currCell)
            for d in 'ESNW':
                if m.maze_map[currCell][d]:
                    if d == 'E':
                        nextCell = (currCell[0], currCell[1] + 1)
                    elif d == 'W':
                        nextCell = (currCell[0], currCell[1] - 1)
                    elif d == 'S':
                        nextCell = (currCell[0] + 1, currCell[1])
                    elif d == 'N':
                        nextCell = (currCell[0] - 1, currCell[1])
                    new_cost = cost[currCell] + 1
                    if nextCell not in explored and nextCell not in [x[1] for x in frontier]:
                        cost[nextCell] = new_cost
                        frontier.append((new_cost, nextCell))
                        path[nextCell] = currCell
    path_list = []
    cell = goal
    if cell in path:
        path_list.append(cell)
        while cell != start:
            cell = path[cell]
            path_list.append(cell)
        path_list.reverse()
    cost = len(path_list) - 1 if path_list else 0
    return path_list, cost, len(explored)

# Greedy Best-First Search (Informed)
def Greedy(m, start, goal):
    frontier = [(distance(start, goal), start)]
    explored = []
    path_list = []
    while frontier:
        _, currCell = frontier.pop(0)
        if currCell in explored:
            continue
        explored.append(currCell)
        path_list.append(currCell)
        if currCell == goal:
            break
        nextCells = []
        for d in 'ESNW':
            if m.maze_map[currCell][d]:
                if d == 'E':
                    nextCell = (currCell[0], currCell[1] + 1)
                elif d == 'W':
                    nextCell = (currCell[0], currCell[1] - 1)
                elif d == 'S':
                    nextCell = (currCell[0] + 1, currCell[1])
                elif d == 'N':
                    nextCell = (currCell[0] - 1, currCell[1])
                if nextCell not in explored:
                    nextCells.append((distance(nextCell, goal), nextCell))
        nextCells.sort()
        frontier.extend(nextCells)
    if path_list[-1] != goal:
        path_list = []
    cost = len(path_list) - 1 if path_list else 0
    return path_list, cost, len(explored)

# A* (Informed)
def AStar(m, start, goal):
    frontier = [(distance(start, goal), start)]
    path = {}
    cost = {start: 0}
    explored = [start]
    while frontier:
        _, currCell = frontier.pop(0)
        if currCell == goal:
            break
        for d in 'ESNW':
            if m.maze_map[currCell][d]:
                if d == 'E':
                    nextCell = (currCell[0], currCell[1] + 1)
                elif d == 'W':
                    nextCell = (currCell[0], currCell[1] - 1)
                elif d == 'S':
                    nextCell = (currCell[0] + 1, currCell[1])
                elif d == 'N':
                    nextCell = (currCell[0] - 1, currCell[1])
                if nextCell in cost:
                    continue
                new_cost = cost[currCell] + 1
                cost[nextCell] = new_cost
                f_score = new_cost + distance(nextCell, goal)
                frontier.append((f_score, nextCell))
                path[nextCell] = currCell
                explored.append(nextCell)
        frontier.sort()
    path_list = []
    cell = goal
    if cell in path:
        path_list.append(cell)
        while cell != start:
            cell = path[cell]
            path_list.append(cell)
        path_list.reverse()
    cost = len(path_list) - 1 if path_list else 0
    return path_list, cost, len(explored)

if __name__ == '__main__':
    algorithms = {
        '1': ('BFS', BFS),    # Uninformed
        '2': ('DFS', DFS),    # Uninformed
        '3': ('DLS', lambda m, s, g: DLS(m, s, g, 10)),  # Uninformed
        '4': ('IDDFS', IDDFS),  # Uninformed
        '5': ('UCS', UCS),    # Uninformed
        '6': ('Greedy', Greedy),  # Informed (G-BFS)
        '7': ('A*', AStar)    # Informed
    }
    
    uninformed = {'1': 'BFS', '2': 'DFS', '3': 'DLS', '4': 'IDDFS', '5': 'UCS'}
    informed = {'6': 'Greedy', '7': 'A*'}
    
    # Select 2 uninformed algorithms
    print("Select 2 uninformed algorithms (1-5):")
    for key, name in uninformed.items():
        print(f"{key}: {name}")
    selections = []
    while len(selections) < 2:
        choice = input("Enter uninformed algorithm number: ")
        if choice in uninformed and choice not in selections:
            selections.append(choice)
        else:
            print("Invalid or duplicate selection. Try again.")
    
    # Select 2 informed algorithms1
    print("\nSelect 2 informed algorithms (6-7):")
    for key, name in informed.items():
        print(f"{key}: {name}")
    while len(selections) < 4:
        choice = input("Enter informed algorithm number: ")
        if choice in informed and choice not in selections:
            selections.append(choice)
        else:
            print("Invalid or duplicate selection. Try again.")
    
    full_name = "Mariam Mohammed Alrashdi "  
    m = maze(50, 50)
    m.CreateMaze(loopPercent=len(full_name))
    
    # Randomly choose start point (1 to 50 for both x and y)
    start = (random.randint(1, 50), random.randint(1, 50))
    goal = (1, 1)
    print(f"\nRandom Start Point: {start}")
    
    agents = {}
    results = {}
    colors = [COLOR.red, COLOR.blue, COLOR.green, COLOR.yellow]
    for i, sel in enumerate(selections):
        alg_name, alg_func = algorithms[sel]
        new_agent = agent(m, x=start[0], y=start[1], color=colors[i], filled=True)
        agents[new_agent] = alg_name
        
        start_time = time.perf_counter()
        path_list, cost, explored_count = alg_func(m, start, goal)
        end_time = time.perf_counter()
        
        path_dict = {}
        if path_list:
            for j in range(len(path_list) - 1):
                path_dict[path_list[j]] = path_list[j + 1]
        
        results[alg_name] = {
            'path': path_list,
            'cost': cost,
            'explored': explored_count,
            'time': end_time - start_time
        }
        
        if path_dict:
            m.tracePath({new_agent: path_dict}, delay=100)
    
    # Prepare table data with full paths and separators
    table_data = []
    min_time = float('inf')
    winner = None
    separator = ["-" * 10, "-" * 20, "-" * 10, "-" * 15, "-" * 10]  # Separator row
    
    for i, (alg_name, data) in enumerate(results.items()):
        if data['path']:
            path_str = "\n".join(f"({x},{y})" for x, y in data['path'])
        else:
            path_str = "No path found"
        
        table_data.append([
            alg_name,
            path_str,
            data['cost'],
            data['explored'],
            f"{data['time']:.4f}"
        ])
        
        # Update winner and min_time
        if data['path'] and data['time'] < min_time:
            min_time = data['time']
            winner = alg_name
        
        # Add separator after each row except the last one
        if i < len(results) - 1:
            table_data.append(separator)
    
    # Print the table with improved formatting and separators
    print("\nMaze Racing Results:")
    print(tabulate(table_data, 
                   headers=["Algorithm", "Path", "Length", "Nodes Explored", "Time (s)"],
                   tablefmt="pretty",
                   stralign="left",
                   numalign="center",
                   maxcolwidths=[10, 20, 10, 15, 10]))
    
    time_str = f"{min_time:.4f}" if winner else "N/A"
    print(f"\nWinner: {winner if winner else 'None'} (Fastest Time: {time_str})")
    
    m.run()