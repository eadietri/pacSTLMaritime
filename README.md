# pacSTL_maritime

This repository accompanies the paper .....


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

# Algorithm for Bounds on $h_\mathtt{orienation\textunderscore halfplane}$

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
&15: \qquad \underline{h} \gets \min(\underline{h}_\mathrm{temp}.v, \overline{h}_\mathrm{temp}.v), \overline{h}  \gets \pi/2
\end{aligned}
$$


---

If $(\underline{h}_{\mathrm{temp}}.clip \oplus \overline{h}_{\mathrm{temp}}.clip) \land (\underline{h}_{\mathrm{temp}}.sgn = \overline{h}_{\mathrm{temp}}.sgn)$:

- If $\underline{h}_{\mathrm{temp}}.sgn = 1$:

$$\underline{h} \gets \min(\underline{h}_{\mathrm{temp}}.v,\, \overline{h}_{\mathrm{temp}}.v), \quad \overline{h} \gets \pi/2$$

- Else:

$$\underline{h} \gets -\pi/2, \quad \overline{h} \gets \max(\underline{h}_{\mathrm{temp}}.v,\, \overline{h}_{\mathrm{temp}}.v)$$

Else:

$$\underline{h} \gets \min(\underline{h}_{\mathrm{temp}}.v,\, \overline{h}_{\mathrm{temp}}.v), \quad \overline{h} \gets \max(\underline{h}_{\mathrm{temp}}.v,\, \overline{h}_{\mathrm{temp}}.v)$$

**Return** $[\underline{h}, \overline{h}] / r_{\mathrm{max}}$

# Installation


# References

[1] E. C. Gezer, M. K. I. Moreau, A. S. Høgden, D. T. Nguyen, R. Skjetne, and A. Sørensen, “Digital-physical testbed for ship autonomy studies in the Marine Cybernetics Laboratory basin,” arXiv:2505.06787, 2025.
