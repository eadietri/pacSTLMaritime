# pacSTL_maritime

This repository accompanies the paper submitted to RA-L: "Staying on Spec: Real-Time Monitoring under Uncertainty with a Maritime Case Study".

# Installation
```bash
git clone https://github.com/eadietri/pacSTL_maritime.git
```

```bash
python -m venv venv
source venv/bin/activate
```

```bash
pip install -e .
```

# Evaluation Parameters

### Reachable Set Parameters
| Parameter | Value|
|-----------|------|
| $\underline{\eta}(t_0)$ | $[\underline{\mathcal{U}_i},\ -0.1,\ -0.092,\ -0.092,\ -0.079,\ -0.1]$ |
| $\overline{\eta}(t_0)$  | $[\overline{\mathcal{U}_i},\ 0.1,\ 0.0111,\ 0,\ 0,\ 0.1]$ |
| $\nu(t_0)$    | $[0,\ 0,\ 0,\ 0,\ 0]$ |
| $\underline{\tau}$| $[0.7,\ -0.1,\ 0,\ 0,\ 0,\ -0.1]$ |
| $\overline{\tau}$| $[1.2,\ 0.1,\ 0,\ 0,\ 0,\ 0.1]$ |
| $\mathcal{U}_1(t_0)$  | $[-0.1,\ 0.1]\ \text{m/s}$ |
| $\mathcal{U}_2(t_0)$ | $[0.1,\ 0.3]\ \text{m/s}$ |
| $\mathcal{U}_3(t_0)$ | $[0.3,\ 0.5]\ \text{m/s}$ |
| $\mathcal{U}_4(t_0)$ | $[0.5,\ 0.7]\ \text{m/s}$ |
| $\underline{b}_{no\\_waves}$ | $[-1.102,\ 0.00764,\ 0,\ 0,\ 0,\ -0.0941]$ |
| $\overline{b}_{no\\_waves}$ | $[0.438,\ 0.230,\ 0,\ 0,\ 0,\ 0.0263]$ |
| $\underline{b}_{waves}$ | $[-0.697,\ -0.258,\ 0,\ 0,\ 0,\ -0.205]$ |
| $\overline{b}_{waves}$ | $[0.720,\ 0.234,\ 0,\ 0,\ 0,\ 0.136]$ |

### Experimental Parameters
| Parameter | Value|
|-----------|------|
| $t_\mathrm{turn}$ | $30 \text{ s}$ |
| $t_\mathrm{parallel}$ | $15 \text{ s}$ |
| $v_\mathrm{des}$ | $0.3 \text{ m s}^{-1}$ |
| $\psi_\mathrm{turn}$ | $0.8 \text{ rad}$ |
| $\tau_\mathrm{real}$ | $[0.5, 0., 0., 0., 0., 0.]$ |
| $\delta_0^E$ | $[5., -1., \pi, 0., 0., 0.]^\dagger$ |
| $\mathbf{p}_\mathrm{goal}^E$ | $[-4., 1.5] \text{m}$ |
| head-on $\delta_0^O$ | $[-2.5, 1.5, -0.15, 0., 0., 0.]^\dagger$ |
| crossing $\delta_0^O$ | $[-2.5, -1., 0.2,  0., 0., 0.]^\dagger$ |
| $\underline{p}_{x,[0.5s, 2.5s]}$ | $[4.7, 4.65, 4.6, 4.55, 4.5]\text{m}$ |
| $\overline{p}_{x,[0.5s, 2.5s]}$ | $[5.3, 5.25, 5.2, 5.15, 5.1]\text{m}$ |
| $[\underline{p}_y, \underline{\psi}, \underline{v}_x, \underline{v}_y]$  | $[-0.3, \pi-0.1, -0.15, -0.05]^\dagger$ |
| $[\overline{p}_y, \overline{\psi}, \overline{v}_x, \overline{v}_y]$ | $[0.3, \pi+0.1, -0.05, 0.05]^\dagger$ |

$^\dagger$ Units: $[\text{m}, \text{m}, \text{rad}, \text{m/s}, \text{m/s}, \text{rad/s} ]$

# Reachable Tube and Set Evaluation

### U1

| No Waves | Time Step | Epsilon|
|----------|-----------|------|
|  | $t=1$ | $0.02626$ |
|  | $t=2$ | $0.02876$ |
|  | $t=3$ | $0.02496$ |
|  | $t=4$ | $0.02626$ |
|  | $t=5$ | $0.03903$ |
|  | Tube | $0.04431$ |

| Waves | Time Step | Epsilon|
|----------|-----------|------|
|  | $t=1$ | $0.02224$ |
|  | $t=2$ | $0.03348$ |
|  | $t=3$ | $0.03233$ |
|  | $t=4$ | $0.02362$ |
|  | $t=5$ | $0.01764$ |
|  | Tube | $0.04431$ |

### U2

| No Waves | Time Step | Epsilon|
|----------|-----------|------|
|  | $t=1$ | $0.02362$ |
|  | $t=2$ | $0.02997$ |
|  | $t=3$ | $0.03795$ |
|  | $t=4$ | $0.03116$ |
|  | $t=5$ | $0.02868$ |
|  | Tube | $0.04534$ |

| Waves | Time Step | Epsilon|
|----------|-----------|------|
|  | $t=1$ | $0.02876$ |
|  | $t=2$ | $0.02224$ |
|  | $t=3$ | $0.02876$ |
|  | $t=4$ | $0.02224$ |
|  | $t=5$ | $0.02626$ |
|  | Tube | $0.03233$ |

### U3

| No Waves | Time Step | Epsilon|
|----------|-----------|------|
|  | $t=1$ | $0.01927$ |
|  | $t=2$ | $0.02868$ |
|  | $t=3$ | $0.02876$ |
|  | $t=4$ | $0.02496$ |
|  | $t=5$ | $0.02224$ |
|  | Tube | $0.02626$ |

| Waves | Time Step | Epsilon|
|----------|-----------|------|
|  | $t=1$ | $0.03462$ |
|  | $t=2$ | $0.02868$ |
|  | $t=3$ | $0.02876$ |
|  | $t=4$ | $0.02626$ |
|  | $t=5$ | $0.02626$ |
|  | Tube | $0.02997$ |

### U4

| No Waves | Time Step | Epsilon|
|----------|-----------|------|
|  | $t=1$ | $0.02626$ |
|  | $t=2$ | $0.02362$ |
|  | $t=3$ | $0.03116$ |
|  | $t=4$ | $0.03233$ |
|  | $t=5$ | $0.03574$ |
|  | Tube | $0.03685$ |

| Waves | Time Step | Epsilon|
|----------|-----------|------|
|  | $t=1$ | $0.03685$ |
|  | $t=2$ | $0.04011$ |
|  | $t=3$ | $0.04011$ |
|  | $t=4$ | $0.04222$ |
|  | $t=5$ | $0.02496$ |
|  | Tube | $0.04431$ |

# Specifics of Vessel Dynamics
Let $\mathbf{v} = [u,v,w]^\top$, $\omega = [p,q,r]^\top$, and $S(\cdot)$ denote the skew-symmetric operator. For solids with uniform density, let the mass be calculated as $m = \rho L B T$ where $L$ is the length of the vessel, $B$ is the beam/width, and $T$ is the height/depth.

Then, we define the rigid-body Coriolis and centripetal terms as follows:

$$
\mathbf{C}_{\mathrm{RB}}(\nu) =
\begin{bmatrix}
    \mathbf{0} & -m S(\omega) \\
    - m S(\mathbf{v}) & - S(\mathbf{I}\omega)
\end{bmatrix}, \quad
\mathbf{I}\omega = [I_x p,\ I_y q,\ I_z r]
$$

where $\mathbf{I}$ and the moments of inertia $I_x, I_y, I_z$ are defined in [1].

For added mass terms, this is partitioned into linear and rotational components:

$$
\mathbf{C}_{\mathrm{A}}(\nu) =
\begin{bmatrix}
    \mathbf{0} & - S(\mathbf{M}_{\mathrm{A,lin}}\mathbf{v}) \\
    - S(\mathbf{M}_{\mathrm{A,lin}}\mathbf{v}) & - S(\mathbf{M}_{\mathrm{A,rot}}\omega)
\end{bmatrix}
$$

Therefore, 

$$
\mathbf{C} = \mathbf{C}_{\mathrm{RB}}(\nu) + \mathbf{C}_{\mathrm{A}}(\nu)
$$

and the added mass and effective mass are defined as:

$$
\mathbf{M}_{RB} = \text{diag}(m,\ m,\ m,\ I_x,\ I_y,\ I_z)
$$

$$
\mathbf{M}_{A} =
\begin{bmatrix}
    \mathbf{M}_{\mathrm{A,lin}} & \mathbf{0}_{3\times3} \\
    \mathbf{0}_{3\times3} & \mathbf{M}_{\mathrm{A,rot}}
\end{bmatrix}, \qquad
\mathbf{M} = \mathbf{M}_A + \mathbf{M}_{RB}
$$

where $\mathbf{M}_{RB}$ is the rigid body mass and inertia.

---

The effective mass, added mass, linear damping, and angular damping coefficients for the **large vessel (L)** are:

$$
\mathbf{M} = \mathrm{diag}(132.0,\ 144.0,\ 240.0,\ 1.9,\ 99.1,\ 100.76)
$$
$$
\mathbf{M}_{\mathrm{A,lin}} = \mathrm{diag}(12.0,\ 24.0,\ 120.0)
$$
$$
\mathbf{M}_{\mathrm{A,rot}} = \mathrm{diag}(0.17,\ 9.01,\ 9.16)
$$
$$
\mathbf{D} = \mathrm{diag}(30.0,\ 30.0,\ 30.0,\ 0.425,\ 22.525,\ 22.90)
$$

And for the **small vessel (S)**:

$$
\mathbf{M} = \mathrm{diag}(26.4,\ 28.8,\ 48,\ 0.212,\ 2.214,\ 2.398)
$$
$$
\mathbf{M}_{\mathrm{A,lin}} = \mathrm{diag}(2.4,\ 4.8,\ 2.4)
$$
$$
\mathbf{M}_{\mathrm{A,rot}} = \mathrm{diag}(1.92,\ 2.013,\ 2.18)
$$
$$
\mathbf{D} = \mathrm{diag}(6.0,\ 6.0,\ 6.0,\ 0.0482,\ 0.5032,\ 0.545)
$$

# Additional Details on Atomic Robustness Predicates

## Relaxation of the collision predicate $\mathtt{time\textunderscore horizon}$ from [2] 

The collision predicate $\mathtt{time\textunderscore horizon}$ in [2] is nonconvex in the other vessel's state, due to its formulation as a difference of convex functions. To address this, we relax the predicate using a two-step solution. Specifically, we replace the distance term of [Eq. (17), 2] with its worst-case value over the position set (i.e., $\kappa_t^{\Box}$). For a fixed $\kappa_t^{\Box}$, the remaining optimization problem over relative speeds is convex for minimization, while the maximization over the reachable ellipsoid is nonconvex, but reduces to a monotone one-dimensional root-finding problem that we solve by bisection. Consequently, the resulting optimization problems can be solved efficiently. 

## Algorithm for Bounds on $h_\mathtt{orienation\textunderscore halfplane}$
**Signature:**
$$[\mathtt{orienation\textunderscore halfplane}]([\underline{\psi}^O, \overline{\psi}^O], \psi^E, \gamma^\psi, \sigma, r_{\max})$$

**Input:** $[\underline{\psi}^O , \overline{\psi}^O]$, $\psi^E$, $\gamma^\psi$, $\sigma$, $r_{\mathrm{max}}$  

**Output:** $[\underline{h}, \overline{h}]$

$$
\begin{aligned}
&1: \gamma_{\mathrm{rel}} \gets \mathrm{normalize\\_radian\\_pi}(\psi^E + \gamma^\psi) \\
&2: \text{for } \psi \in [\underline{\psi}^O , \overline{\psi}^O]: \\
&3: \quad \Delta \gets \mathrm{normalize\\_radian\\_pi}(\psi - \gamma_{\mathrm{rel}}) \\
&4: \quad \mathrm{sgn} \gets -1\sigma \text{ if } \Delta < 0 \text{ else } 1\sigma \\
&5: \quad \text{if } |\Delta| > \pi/2: \\
&6: \qquad clip \gets \mathrm{True} \\
&7: \qquad \Delta \gets \pi - |\Delta| \\
&8: \quad v = sgn |\Delta| \\
&9: \quad \text{if } \psi = \underline{\psi}^O: \\
&10: \qquad \underline{h}_\mathrm{temp} \gets sgn, v, clip \\
&11: \quad \text{else}\\
&12: \qquad \overline{h}_\mathrm{temp} \gets sgn, v, clip \\
&13: \text{if } \underline{h}_\mathrm{temp}.clip \oplus \overline{h}_\mathrm{temp}.clip) \land (\underline{h}_\mathrm{temp}.sgn = \overline{h}_\mathrm{temp}.sgn):\\
&14: \quad \text{if } \underline{h}_\mathrm{temp}.sgn = 1:\\
&15: \qquad \underline{h} \gets \min(\underline{h}_\mathrm{temp}.v, \overline{h}_\mathrm{temp}.v), \overline{h}  \gets \pi/2 \\
&16: \quad \text{else} \\
&17: \qquad \underline{h} \gets -\pi/2, \overline{h}  \gets \max(\underline{h}_\mathrm{temp}.v, \overline{h}_\mathrm{temp}.v) \\
&18: \text{else}\\
&19: \quad \underline{h} \gets \min(\underline{h}_\mathrm{temp}.v, \overline{h}_\mathrm{temp}.v)\\
&20: \quad \overline{h}  \gets \max(\underline{h}_\mathrm{temp}.v, \overline{h}_\mathrm{temp}.v) \\
&21: \text{return } [\underline{h}, \overline{h}] / r_\mathrm{max}
\end{aligned}
$$

# Additional Results

<div align="center">

<img src="real_world_experiments/data_analysis_paper/crossing_robustness.png" width="450" alt="Crossing robustness">

Smoothed mean of pacSTL robustness intervals over time (dark, inner band), with $\pm 1$ standard deviation (light, outer band) in still-water conditions [blue] and waves [yellow] for 12 crossing encounters.

</div>

<div align="center">

<img src="real_world_experiments/data_analysis_paper/reachablesetablation.png" width="850" alt="">
 
We investigate a real-world data-efficient approach for data-driven reachability that ensures validity of PAC guarantees upon deployment. In the maritime setting, uncertainty in the other traffic participant arises largely from imperfect predictions of its course and velocity. Specifically, the reachable sets span a range of possible control inputs $\tau$; this uncertainty dominates the resulting sets. The effect of the disturbance $b$ is small in comparison. To further investigate the influence of $b$, we conducted an ablation study. When $\tau$ is held constant, the top row of the above figure shows the substantial increase in volume of the reachable sets that occurs when incorporating $b$. The combined volume of the sets increases from $3.62\times 10^{-18}$ without $b$ to $6.74\times 10^{-6}$ with $b$. In contrast, when uncertainty in $\tau$ is included, the combined volume is approximately $0.03$ in both cases, indicating that the effect of $b$ is largely masked by the uncertainty in the control inputs. 

</div>

# References

[1] E. C. Gezer, M. K. I. Moreau, A. S. Høgden, D. T. Nguyen, R. Skjetne, and A. Sørensen, “Digital-physical testbed for ship autonomy studies in the Marine Cybernetics Laboratory basin,” arXiv:2505.06787, 2025.

[2] M. M¨uller, F. Finkeldei, H. Krasowski, et al., “Falsification-Driven Reinforcement Learning for Maritime Motion Planning,” arXiv:2510.06970, 2025.
