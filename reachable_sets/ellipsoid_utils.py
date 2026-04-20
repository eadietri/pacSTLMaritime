import numpy as np 
import cvxpy as cp
from scipy.special import gamma
from scipy.optimize import minimize, NonlinearConstraint
from numpy.linalg import det, inv
import matplotlib.pyplot as plt


# Calculate Ellipsoid
def calculate_reachable_sets(xs, normp):
    xs = np.array(xs).T
    n = np.shape(xs)[0]
    m = np.shape(xs)[1]

    A = cp.Variable((n, n), symmetric=True)
    b = cp.Variable((n,1))

    # ------------------------------------------------------------------
    # objective --------------------------------------------------------
    n = A.shape[0]                       # matrix dimension
    objective = cp.Maximize(cp.log_det(A))

    # ------------------------------------------------------------------
    # constraints ------------------------------------------------------
    residual = A @ xs - b @ np.ones((1,m))
    col_norm_constraints = [
        cp.norm(residual[:, j], normp) <= 1
        for j in range(m)
    ]

    constraints = col_norm_constraints #+ bounds 

    # ------------------------------------------------------------------
    # solve ------------------------------------------------------------

    problem = cp.Problem(objective, constraints)
    problem.solve(solver=cp.SCS)

    print("Optimal value :", problem.value)
    print("A* =", A.value)
    print("b* =", b.value)
    print("volume proxy:", np.log(np.linalg.det(A.value)))
    if problem.status not in ["optimal", "optimal_inaccurate"]:
        print("Optimization failed with status:", problem.status)
    else:
        print("Optimization succeeded.")
    return problem.value, A.value, b.value

# constraint for "in ellipsoid"
def in_ellipsoid(A, b, p):
    p = np.asarray(p,  dtype=float).ravel()
    b = np.asarray(b,  dtype=float).ravel()  
    return np.linalg.norm(A @ p - b)



def ellipsoid_volume(A: np.ndarray, b: np.ndarray) -> float:
    Q = A.T @ A
    Q_inv = inv(Q)
    c = Q_inv @ A.T @ b
    r = b.T @ A @ Q_inv @ A.T @ b - b.T @ b + 1

    n = A.shape[1]  # dimensionality of the ellipsoid

    volume = (np.pi ** (n / 2)) / gamma(n / 2 + 1) * (r ** (n / 2)) / np.sqrt(det(Q))
    return volume


def convert_A_b_to_Q_c_r(A, b):
    """
    Convert ellipsoid of form ||A x - b|| <= 1
    into standard ellipsoid form: (x - c)^T Q (x - c) <= r
    Returns (Q, c, r)
    """
    Q = A.T @ A
    Q_inv = np.linalg.inv(Q)
    c = Q_inv @ A.T @ b
    r = (b.T @ A @ Q_inv @ A.T @ b) - (b.T @ b) + 1
    return Q, c, r

def plot_ellipse(Q, c, r, ax=None, alpha=0.15, color='green', **kwargs):
    """
    Plot ellipse defined by (x-c)^T Q (x-c) <= r in 2D
    """
    eigvals, eigvecs = np.linalg.eigh(Q)
    theta = np.linspace(0, 2 * np.pi, 200)
    circle = np.stack([np.cos(theta), np.sin(theta)])
    # Scale the ellipse by sqrt(r)
    ellipse = eigvecs @ np.diag(np.sqrt(r) / np.sqrt(eigvals)) @ circle
    ellipse = ellipse.T + c
    if ax is None:
        fig, ax = plt.subplots()
    ax.plot(ellipse[:, 0], ellipse[:, 1], **kwargs, color=color, alpha=alpha)
    return ax

def ellipsoid_to_2d(A, b, diml, dimh):
    """
    Show ellipsoid ||A x - b|| <= 1 from nD to 2D.
    Returns (Q_2d, c_2d, r)
    Not a projection
    """
    indices = [diml, dimh]
    Q, c, r = convert_A_b_to_Q_c_r(A, b)
    Q_2d = Q[np.ix_(indices, indices)]
    c_2d = c[indices]
    return Q_2d, c_2d, r

def ellipsoid_distance(x, A, b, p=2):
    x = np.asarray(x, dtype=float).ravel()
    return np.linalg.norm(A @ x - b, ord=p)

def plot(ax, step_data, A, b, data):
    def myminval(fn, x0):
        res = minimize(
            fn,
            x0=np.atleast_1d(x0),          # ensure array shape (k,)
            method="Nelder-Mead",
            options=dict(xatol=1e-6, fatol=1e-6, maxfev=200*len(np.atleast_1d(x0)),
                        disp=False))
        return res.fun

    def proj_to_2_plotting(x, y, A, b, p, centre):

        def objective(v):                         # v has length 4
            return ellipsoid_distance(
                np.concatenate((np.array([x, y]), v)), A, b, p)

        # good initial guess = centre’s coordinates for those dims
        return myminval(objective, centre)
    

    xc = np.mean(step_data[:, [2, 3, 4, 5]], axis=0)

    xlo = step_data.min(axis=0)*2   # [x_min, y_min, z_min]
    xhi = step_data.max(axis=0)*2   # [x_max, y_max, z_max]

    xmin = xlo[0] - 0.45 * (xhi[0] - xlo[0])
    xmax = xhi[0] + 0.45 * (xhi[0] - xlo[0])
    ymin = xlo[1] - 0.45 * (xhi[1] - xlo[1])
    ymax = xhi[1] + 0.45 * (xhi[1] - xlo[1])

    nmgrid = 100
    x_grid = np.linspace(xmin, xmax, nmgrid)
    y_grid = np.linspace(ymin, ymax, nmgrid)

    [X, Y] = np.meshgrid(x_grid, y_grid)
    Zxy_full = np.zeros((nmgrid, nmgrid))
    for i in range(nmgrid):
        for j in range(nmgrid):
            Zxy_full[i, j] = proj_to_2_plotting(X[i, j], Y[i, j], A, b, 2, xc)
           
    ax.plot(step_data[:, 0], step_data[:, 1], marker=".", linestyle='None', color='red')
    ax.contour(X, Y, Zxy_full, levels=[1], colors=['red'], linewidths=1.5)
    ax.set_xlabel('X Position')
    ax.set_ylabel('Y Position')
    ax.set_title('Ellipsoidal Reachable Set Projection')