from pyamaze import maze, agent, textLabel
from queue import PriorityQueue

# Heuristic function (Manhattan Distance)
def h(cell1, cell2):
    x1, y1 = cell1
    x2, y2 = cell2
    return abs(x1 - x2) + abs(y1 - y2)

def aStar(m, start=None):
    if start is None:
        start = (m.rows, m.cols)  # Starting point

    g_score = {cell: float('inf') for cell in m.grid}  # Distance from start
    g_score[start] = 0
    f_score = {cell: float('inf') for cell in m.grid}  # Estimated distance to goal
    f_score[start] = h(start, (1, 1))

    open = PriorityQueue()
    open.put((f_score[start], start))  # (priority, cell)

    aPath = {}  # Initialize the path dictionary
    searchPath = []  # Initialize the search path list

    while not open.empty():
        currCell = open.get()[1]  # Get the cell with the lowest f_score
        searchPath.append(currCell)  # Track the cells visited in the search

        if currCell == (1, 1):  # Reached the goal
            break

        for d in 'ESNW':
            if m.maze_map[currCell][d]:
                if d == 'E':
                    ChildCell = (currCell[0], currCell[1] + 1)
                elif d == 'W':
                    ChildCell = (currCell[0], currCell[1] - 1)
                elif d == 'N':
                    ChildCell = (currCell[0] - 1, currCell[1])
                elif d == 'S':
                    ChildCell = (currCell[0] + 1, currCell[1])

                temp_g_score = g_score[currCell] + 1
                temp_f_score = temp_g_score + h(ChildCell, (1, 1))

                if temp_f_score < f_score[ChildCell]:
                    g_score[ChildCell] = temp_g_score
                    f_score[ChildCell] = temp_f_score
                    open.put((temp_f_score, ChildCell))
                    aPath[ChildCell] = currCell

    # Reconstruct the path
    fwdPath = {}
    cell = (1, 1)
    while cell != start:
        fwdPath[aPath[cell]] = cell
        cell = aPath[cell]

    return fwdPath, searchPath, aPath

if __name__ == '__main__':
    m = maze(20, 20)
    m.CreateMaze()
    
    # Run A* algorithm and get paths
    fwdPath, searchPath, aPath = aStar(m)

    # Create an agent with footprints enabled and set the trail color
    a = agent(m, footprints=True, color='red', shape='arrow')  # Agent will be red and leave red footprints
    m.tracePath({a: fwdPath}, delay=100)  # Trace the path without color argument

    # Display path length using textLabel
    l = textLabel(m, 'A Star Path Length', len(fwdPath) + 1)

    m.run()