# Warehouse Path Planner

Finds the shortest route for a mobile robot across a grid map using the A* algorithm.

## Run

```bash
python3 planner.py warehouse.txt
python3 -m unittest -v
```

## Map format

`S` start, `G` goal, `#` shelf or wall, `.` free floor. The route is drawn with `*`.

## How it works

A* explores cells in order of distance travelled plus Manhattan distance to the goal. With four-direction movement that estimate never overestimates, so the route found is a shortest one.

## Next steps

Multiple robots with collision avoidance, turning costs, and an animated web view.
