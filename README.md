# vision-guidance

Simulation-first research platform for adaptive industrial visual robot guidance.

## Mission

Build a robot guidance system that uses camera observations to generate and continuously correct non-contact inspection motion along known or previously unseen objects. The central demonstrator is a robot-mounted camera following an arbitrary physical edge while maintaining a specified relative position and orientation. Begin with planar geometry; extend to spatial edges and surface normals once depth is observable.

This is an R&D platform for comparing classical computer vision, learned perception and hybrid methods. It is not a general-purpose robotics stack or a bin-picking project.

## Start here

- [AGENTS.md](AGENTS.md): implementation-agent brief and working principles.
- [DESIGN.md](DESIGN.md): system boundaries, simulation and data contracts.
- [EXPERIMENTS.md](EXPERIMENTS.md): staged demonstrators and evaluation protocols.
- [ROADMAP.md](ROADMAP.md): initial implementation sequence and acceptance gates.
- [ECOSYSTEM.md](ECOSYSTEM.md): existing repositories and integration opportunities.

## First milestone

A fully virtual robot follows a previously unseen planar contour using rendered camera observations and estimated calibration. The true scene is available to evaluation, never as an implicit input to the controller. An external camera acquires the contour; an eye-in-hand camera provides local feedback. The system reports metric path and orientation errors and handles missing observations explicitly.

Start with the smallest working closed loop, not with a complete studio, neural model zoo or universal simulator. The same guidance logic should eventually run with real sensor and robot adapters.
