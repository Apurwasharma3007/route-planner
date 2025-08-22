Route Planner 🚀
🔹 Problem Statement

In many real-world applications, finding the shortest path between points is essential (e.g., navigation, logistics, and network routing). This project implements a Route Planner using graph algorithms in C++, allowing users to compute and compare optimized paths in weighted graphs.

Operations:

1️⃣ Dijkstra(node1, node2) → Finds the shortest path between two nodes (non-negative weights).
2️⃣ Bellman-Ford(node1, node2) → Computes shortest path even with negative edge weights.
3️⃣ Floyd-Warshall() → Calculates shortest paths between all pairs of nodes.
4️⃣ A*(node1, node2) → Uses heuristic-based search for efficient pathfinding.

🔹 Input Format

1️⃣ N M → Number of nodes (N) and edges (M)
2️⃣ Edges → u v w (edge from u to v with weight w)
3️⃣ Source and Destination → src dst

🔹 Example Input & Output

Input:

5 6
0 1 2
0 2 4
1 2 1
1 3 7
2 4 3
3 4 1
0 4


Output:

Dijkstra Distance: 6
Path: 0 1 2 4 
A* Distance: 6
Path: 0 1 2 4

🔹 Features

Implements 4 major shortest path algorithms: Dijkstra, Bellman-Ford, Floyd-Warshall, A*

Handles weighted graphs efficiently

Supports path reconstruction and distance calculation

Easy to extend to real-world map data with lat/lon coordinates
