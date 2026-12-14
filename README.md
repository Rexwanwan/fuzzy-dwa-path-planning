

https://github.com/user-attachments/assets/fd21f7bd-138b-4d78-9e84-2a55b50d1b0b



# fuzzy-dwa-path-planning
Fuzzy-Decision-Based Dynamic Window Approach for local path planning (MATLAB/ROS/Gazebo). Published at CACS 2025.
## Abstract
Traditional Dynamic Window Approach (DWA) algorithms rely on fixed objective function weights ($\alpha, \beta, \gamma$) for goal heading, obstacle clearance, and velocity preference. In narrow, unstructured, or dynamic environments, static weights often lead to overly conservative movement, path oscillation, or local minima stagnation (the Freezing Robot Problem).

This project proposes an **Adaptive Fuzzy-DWA Local Planner** integrated with a **Zero-Order Sugeno Fuzzy Decision-Making (FDM)** system. By evaluating real-time obstacle proximity and distribution across overlapping front, left, and right perception sectors, the controller dynamically tunes DWA weights to balance navigation efficiency and collision safety across both MATLAB kinematic simulations and ROS/Gazebo 3D physics environments.

## Method
At each control cycle, DWA evaluates candidate trajectories $(v, \omega)$ using a weighted cost function:

$$G(v,\omega) = \sigma\big(\alpha \cdot \text{heading}(v,\omega) + \beta \cdot \text{dist}(v,\omega) + \gamma \cdot \text{velocity}(v,\omega)\big)$$

* **Overlapping Multi-Sector Perception:** Divides forward LiDAR/Costmap readings into Front ($-30^\circ$ to $+30^\circ$), Left ($+15^\circ$ to $+100^\circ$), and Right ($-100^\circ$ to $-15^\circ$) sectors with a $15^\circ$ overlap to prevent abrupt rule switching.
* **Noise-Tolerant Fuzzification:** Employs trapezoidal membership functions (`Near`, `Far`) to absorb sensor noise and smooth transitions.
* **Real-Time Weight Tuning:** Uses a lightweight Zero-Order Sugeno inference model (8-rule base) to dynamically adjust $\alpha$, $\beta$, and $\gamma$ without heavy defuzzification overhead.

## Simulation Results

### 1. MATLAB Kinematic Benchmarks (CACS 2025)
In a mixed dynamic and static obstacle scenario, the proposed Fuzzy-DWA avoids freezing behavior and maintains smooth trajectories:

| Metric | Traditional DWA | Fuzzy Decision-Based DWA | Improvement |
| :--- | :---: | :---: | :---: |
| **Travel Time (sec)** | 189.74 | **86.82** | **-54.2%** |
| **Travel Distance (m)** | 16.400 | **14.562** | **-11.2%** |

*(Additional static benchmarks also show travel time reductions of **61.7%** in dense obstacles and **80.2%** in sparse obstacles.)*

### 2. ROS & Gazebo 3D Physics Validation
Tested across 10 repeated trials per map (`max_vel_x = 0.22 m/s`) with the global planner disabled to isolate local planning robustness:

| Gazebo Map | Traditional DWA ($Mean \pm SD$) | Fuzzy-DWA ($Mean \pm SD$) | Time Variance Reduction |
| :--- | :---: | :---: | :---: |
| **Multi-Obstacle Map** | $29.13 \pm 5.79\text{ s}$ | **$26.40 \pm 1.16\text{ s}$** | **-80.0%** |
| **Hexagonal Map** | $25.62 \pm 2.32\text{ s}$ | **$23.57 \pm 0.14\text{ s}$** | **-94.1%** |
| **TurtleBot3 House** | $38.20 \pm 11.75\text{ s}$ | **$34.64 \pm 5.02\text{ s}$** | **-57.3%** |

## Platform & Target Hardware
* **Simulation:** MATLAB (Fuzzy Logic Toolbox), ROS (`move_base`, `costmap_2d`), Gazebo
* **Target Hardware:** Yahboom Transbot (Tracked Mobile Robot), NVIDIA Jetson Nano, SLAMTEC RPLIDAR A1M8

## Citation
```bibtex
@inproceedings{wan2025fuzzydwa,
  author    = {Wan, Yung-Ching and Cheng, Ying-Jen},
  title     = {Local Path Planning Algorithm Based on Fuzzy Decision and Dynamic Window Approach},
  booktitle = {2025 International Automatic Control Conference (CACS)},
  address   = {Hsinchu, Taiwan},
  month     = nov,
  year      = {2025}
}
```
