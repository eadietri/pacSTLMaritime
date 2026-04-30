# pacSTL_maritime

This repository accompanies the paper .....


# Specifics of Vessel Dynamics
Let $\mathbf{v} = [u,v,w]^\top$, $\omega = [p,q,r]^\top$, and $S(\cdot)$ denote the skew-symmetric operator. For solids with uniform density, let the mass be calculated as $m = \rho L B T$ where $L$ is the length of the vessel, $B$ is the beam/width, and $T$ is the height/depth.

Then, we define the rigid-body Coriolis and centripetal terms as follows:
\begin{equation}
    \mathbf{C}_{\mathrm{RB}}(\nu) =
\begin{bmatrix}
    \mathbf{0} & -m S(\omega) \\
    - m S(\mathbf{v}) & - S(\mathbf{I}\omega)
\end{bmatrix}, \quad
    \mathbf{I}\omega = [I_x p, I_y q, I_z r], 
\end{equation}
where $\mathbf{I}$ and the moments of inertia $I_x, I_y, I_z$ are defined in \cite{gezer2025digital}. 
For added mass terms, this is partitioned into linear and rotational components,
\begin{equation}
    \mathbf{C}_{\mathrm{A}}(\nu) =
    \begin{bmatrix}
        \mathbf{0} & - S(\mathbf{M}_{\mathrm{A,lin}}\mathbf{v}) \\
        - S(\mathbf{M}_{\mathrm{A,lin}}\mathbf{v}) & - S(\mathbf{M}_{\mathrm{A,rot}}\omega)
    \end{bmatrix}.
\end{equation}
Therefore, $\mathbf{C} = \mathbf{C}_{\mathrm{RB}}(\nu) + \mathbf{C}_{\mathrm{A}}(\nu)$.
Further, the added mass and effective mass is defined as
\begin{align}
    \mathbf{M}_{RB} &= \text{diag}(m, m, m, I_x, I_y, I_z),\\
    \mathbf{M}_{A} &= \begin{bmatrix}\mathbf{M}_{\mathrm{A,lin}} & \mathbf{0}_{3\times3} \\
    \mathbf{0}_{3\times3} & \mathbf{M}_{\mathrm{A,rot}}\end{bmatrix}, \quad \mathbf{M} = \mathbf{M}_A + \mathbf{M}_{RB}
\end{align}
where $\mathbf{M}_{RB}$ is the rigid body mass and inertia.
The effective mass, added mass, linear damping, and angular damping coefficients for the large vessel, \textbf{L} are defined as:
\begin{align}
    % L &= 2.578, \quad T = 0.02, \quad B=0.440\\
    \mathbf{M} &= \mathrm{diag}(132.0, 144.0, 240.0, 1.9, 99.1, 100.76), \\
    \mathbf{M}_{\mathrm{A,lin}} &= \mathrm{diag}(12.0, 24.0, 120.0), \\
    \mathbf{M}_{\mathrm{A,rot}} &= \mathrm{diag}(0.17, 9.01, 9.16),\\
    \mathbf{D} &= \mathrm{diag}(30.0, 30.0, 30.0, 0.425, 22.525, 22.90).
\end{align}
and as follows for the small vessel, \textbf{S}:
\begin{align}
    % L &= 1.0, \quad T = 0.08, \quad B=0.3\\
    \mathbf{M} &= \mathrm{diag}(26.4, 28.8, 48, 0.212, 2.214, 2.398), \\
    % \mathbf{M_{A}} &= \mathrm{diag}(2.4, 4.8, 2.4, 1.92, 2.013, 2.18),  \\
    \mathbf{M}_{\mathrm{A,lin}} &= \mathrm{diag}(2.4, 4.8, 2.4) \\
    \mathbf{M}_{\mathrm{A,rot}} &= \mathrm{diag}(1.92, 2.013, 2.18), \\
    \mathbf{D} &= \mathrm{diag}(6.0, 6.0, 6.0, 0.0482, 0.5032. 0.545).
\end{align}