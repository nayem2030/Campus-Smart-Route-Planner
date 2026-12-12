# Campus Smart Route Planner

A desktop application written in **C** with **raylib** that finds the best walking route between places on the **Green University of Bangladesh (GUB)** campus using **Dijkstra's algorithm**.

> CSE 208 Algorithms Lab - Individual Project (Fall 2026)
> Author: Md. Nayem Hasan - Department of CSE, Green University of Bangladesh

The shortest path is not always the best path on a campus. In the rain students want covered roads, between classes some roads are crowded, and sometimes a road is closed. This program understands all of that.

## Features

- Real GUB campus map converted into a weighted graph (22 nodes, 33 roads)
- **Three route modes**: Shortest, Smart, Rain
- **Road closure**: right-click any road to close/open it, the route is recalculated instantly
- Shows **"No route available"** when every path is blocked
- Two versions of Dijkstra: **adjacency matrix** `O(V^2)` and **adjacency list + min-heap** `O((V+E) log V)`
- **Bellman-Ford** used to cross-check the answers of Dijkstra
- Built-in **benchmark** (50 / 200 / 1000 nodes): matrix vs heap
- Map is just a text file (`campus.txt`), so any other place can be used

## Route modes

Every road gets a cost. Distance, crowd and roof status are normalised to 0..1 and added with weights.

| Mode | Distance | Crowd | No roof | Purpose |
|---|---|---|---|---|
| Shortest | cost = meters | - | - | Only the shortest walk |
| Smart | 0.60 | 0.25 | 0.15 | Short and not crowded |
| Rain | 0.25 | 0.15 | 0.60 | Avoids roads without a roof |

## Screenshots

| Shortest | Smart | Rain |
|---|---|---|
| ![Shortest]([docs/shortest.png](https://res.cloudinary.com/kaxoehwa/image/upload/f_auto,q_auto/6)) | ![Smart]([docs/smart.png](https://res.cloudinary.com/kaxoehwa/image/upload/f_auto,q_auto/7)) | ![Rain]([docs/rain.png](https://res.cloudinary.com/kaxoehwa/image/upload/f_auto,q_auto/8)) |

## How to build and run (Windows)

**Needs:** GCC (MinGW-w64 / w64devkit) in PATH. raylib is already included in the `raylib/` folder.

1. Clone or download this repository and open the folder in VS Code.
2. Build and run with one of these:
   - Press `Ctrl + Shift + B` in VS Code, or
   - Double-click `build.bat`, or
   - Run in the terminal:

```bash
gcc main.c -o planner.exe -std=gnu99 -O2 -Wall -I raylib/include -L raylib/lib -lraylib -lopengl32 -lgdi32 -lwinmm -lshell32
./planner.exe
```

3. Console test without a window (routes, road closure, Bellman-Ford check, benchmark):

```bash
./planner.exe --test
./planner.exe --test Bus_Stand Cafeteria
```

Run the program from the project folder, because it reads `campus.txt` and `map.png` from the current folder.

## Controls

| Action | Result |
|---|---|
| Left click a place | First click = From, second click = To |
| Right click a road | Close / open the road |
| `1` `2` `3` | Shortest / Smart / Rain mode |
| `T` | Run benchmark |
| `R` | Open all roads |
| `C` | Clear selection |

## Map file format (`campus.txt`)

```
22                              <- number of nodes
Main_Gate 50 592                <- name  x  y   (pixel position on map.png)
...
33                              <- number of roads
Main_Gate Jn8 70 2 0            <- A  B  distance(m)  crowd(1-5)  covered(1/0)
```

Nodes whose name starts with `Jn` are road junctions (small dots, not clickable).

## Algorithms and complexity

| Algorithm | Time | Used for |
|---|---|---|
| Dijkstra, adjacency matrix | O(V^2) | Route finding |
| Dijkstra, adjacency list + min-heap | O((V+E) log V) | Route finding (faster on big graphs) |
| Bellman-Ford | O(V*E) | Verifying Dijkstra |

## Project structure

```
main.c          whole program (graph, algorithms, GUI)
campus.txt      places and roads of the GUB campus
map.png         campus map used as background
build.bat       build and run script
raylib/         raylib headers and library (zlib license)
.vscode/        Ctrl+Shift+B build task
docs/           screenshots
```

## License

Source code: MIT License (see `LICENSE`). raylib is under the zlib license (see `raylib/LICENSE.txt`).
