CAMPUS SMART ROUTE PLANNER  (CSE 208 Project)

KIVABE CHALABE
1. Zip file ta Extract koro (Desktop e). Ekta folder pabe: CampusPlanner
2. VS Code kholo -> File -> Open Folder -> CampusPlanner select koro
   (Explorer e main.c, campus.txt, build.bat, map.png dekha jabe - kono folder er bhitore folder noy)
3. main.c e click koro, tarpor  Ctrl + Shift + B  chapo
4. Compile hobe, tarpor GUI window khulbe

FOLDER ER FILE
  main.c          -> pura code (Dijkstra, Heap, Bellman-Ford, GUI)
  campus.txt      -> building, rasta (distance, crowd, covered)
  map.png         -> map er background (nijer GUB map diye replace korte paro, nam same rakhbe: map.png, size 900x720 vallo)
  build.bat       -> compile + run script
  .vscode/tasks.json -> Ctrl+Shift+B er setup
  raylib/         -> GUI library (alada install lagbe na)

SHARTO: PC te gcc (MinGW / w64devkit) PATH e thakte hobe. Check: terminal e  gcc --version

GUI TE KI KORBE
  Left click building   : prothome Source, tarpor Destination
  Right click rasta     : rasta bondho / chalu (Road Closure)
  Shortest / Smart      : shudhu distance  vs  distance+crowd+covered
  Rain Mode             : ছাদ (covered) rasta ke beshi priority
  Min-Heap / Matrix     : kon Dijkstra chalbe
  Benchmark button      : 50 / 200 / 1000 node e Matrix vs Heap time

campus.txt FORMAT
  prothom line = node sonkha, tarpor protita line: NAAM  x  y   (x y = map e position)
  tarpor edge sonkha, tarpor protita line: u v distance crowd(1-5) covered(0/1)
  (u v = node er number, 0 theke shuru)
Map e mouse nilei niche x,y dekha jay - oi number campus.txt e boshabe.

--- MAIL E PATHANOR JONNO ---
Email e .exe ar .bat file block hoy, tai ei zip e planner.exe nei ar build.bat er nam build.bat.txt.
Extract korar por:  build.bat.txt  ->  rename kore  build.bat  koro  (".txt" ta muche felo).
Tarpor VS Code e Ctrl + Shift + B chapo, planner.exe nijei toiri hobe.
