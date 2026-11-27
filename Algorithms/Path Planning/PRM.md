# PRM (Probabilistic Roadmap)

A probabilistic roadmap pays for collision checking **before** a particular route is needed. Sample valid robot configurations, connect nearby samples with feasible local motions, and keep the resulting graph. For a new start and goal in the same static scene, attach both to the graph and search it. A warehouse robot repeatedly crossing the same rooms is a better fit than a robot facing a different obstacle layout on every query.

---

## 🗺️ Building the roadmap

1. Define the [[Configuration Space]]. A point robot on a floor might need only $(x,y)$; a six-joint arm needs a joint vector. Collision tests use the *whole robot*, not just its base or end effector.
2. Sample configurations and retain collision-free ones as **milestones**. Choose a distance suited to the space: angles wrap, and metres are not interchangeable with radians without a weighting convention.
3. For each milestone, propose nearby neighbors. A local planner interpolates or steers between each pair; accept an edge only if the motion is valid. Two valid endpoints can have a wall between them.
4. Store edge costs and reuse the graph. Use undirected edges only when traversing the local motion in reverse is also feasible. Collision-free straight interpolation is not a steering law for a car with a minimum turning radius.

---

## 🚪 Three trips, one doorway

Consider a point robot in two rooms separated by a wall at $x=0$. The only opening is $-0.25<y<0.25$. Here is **one possible sampled roadmap**, not a claim that random sampling always finds the doorway. Edge weights are Euclidean lengths; points used as query endpoints are already milestones to keep attachment costs out of the arithmetic.

| Milestone | Coordinates | Role |
|---|---|---|
| A | (−2, 1) | Upper left |
| B | (−2, −1) | Lower left |
| L | (−1, 0) | Left approach |
| R | (1, 0) | Right approach |
| C | (2, 1) | Upper right |
| D | (2, −1) | Lower right |

The stored edges are `A–B`, `A–L`, `B–L`, `L–R`, `R–C`, `R–D`, and `C–D`. A candidate `A–C` crosses the wall at $y=1$ and is rejected. `L–R` crosses it at $y=0$ and is accepted. Search the **same seven edges** for each trip:

| Query | Shortest path on the stored graph | Length |
|---|---|---:|
| A → C | A–L–R–C | $2+2\sqrt{2}$ |
| B → D | B–L–R–D | $2+2\sqrt{2}$ |
| A → B | A–B | $2$ |

For a query *between* milestones, check the start and goal and validate their attachment edges just like construction edges. If the door closes, `L–R` is stale. If the robot is a disc of radius 0.3, it never fit through this 0.5-wide opening in the first place. Neither case is repaired by a better graph-search heuristic.

---

## 🔍 Failure modes and guarantees

- **Narrow passages:** few samples land near the approaches, or no tested local connection threads the gap. Increasing neighbor count can help connectivity but cannot make a colliding edge valid. Plot rejected edges and connected components before blaming the search.
- **Motion resolution:** sampling a segment too coarsely can step over a thin obstacle. Validate continuously when supported or choose interpolation resolution from the geometry and clearance requirements, not the screen's pixel size.
- **Failure to find a path is not proof none exists.** Probabilistic completeness is a limiting statement under sampling, clearance, and local-planner assumptions; finite runs can fail on feasible scenes.
- **PRM versus PRM\*:** a shortest path on a finite roadmap need not be a shortest continuous path. PRM\* uses a connection rule that scales with sample count (for example a suitable $k\log n$ neighbor schedule) for asymptotic optimality under its assumptions; a fixed small neighbor count does not inherit that result.
- **Reuse boundary:** changing payload geometry, joint limits, obstacle occupancy, or the local planner can invalidate previously checked motions. In [[OMPL]], distinguish clearing the query from clearing the planner's roadmap.

---

## ⚖️ Choosing a planner

| Planner | Work reused or prioritized | Good reason to choose it |
|---|---|---|
| PRM | Reuses a collision-checked graph | Many routes in one stable model |
| Lazy PRM | Defers edge validation until a candidate path needs it | Collision checks dominate and many proposed edges are never queried |
| PRM\* | Scales the connection neighborhood as samples increase | Improving solution quality over time matters |
| [[RRT]] | Grows a tree rooted at a query state | Explore rapidly for one query rather than prebuilding coverage |
| [[RRT-Connect]] | Tries to connect trees grown from both ends | Fast feasible single-query paths where bidirectional extension is valid |
| Grid search | Uses an explicit discretization | A small low-dimensional grid fits memory and resolution has a clear meaning |

---

## 📚 Sources and connections

- [Kavraki et al., *Probabilistic Roadmaps for Path Planning in High-Dimensional Configuration Spaces*](https://doi.org/10.1109/70.508439) — original learning/query formulation.
- [Karaman & Frazzoli, *Sampling-based Algorithms for Optimal Motion Planning*](https://arxiv.org/abs/1105.1186) — completeness, optimality, and connection scaling.
- [OMPL PRM class reference](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1PRM.html) — roadmap construction, query reuse, and connection strategies.
